#!/usr/bin/env python3
"""Own one ArduPlane process and adapt verified FBWA RC inputs over JSON lockstep."""
import csv
import hashlib
import ipaddress
import json
import math
import os
from pathlib import Path
import selectors
import signal
import socket
import struct
import subprocess
import sys
import time
from collections import deque
from x6pro_link import NativeLink
from contextlib import nullcontext

os.environ["MAVLINK20"] = "1"
from pymavlink.dialects.v20 import ardupilotmega as mavlink

LOOPBACK = "127.0.0.1"
SERVO = struct.Struct("<HHI16H")
GCS_ID = 255


def write_json(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, indent=2), encoding="utf-8")
    temp.replace(path)


def link_addresses():
    # Only the existing WSL virtual Ethernet point-to-point link is allowed.
    route = json.loads(subprocess.check_output(["ip", "-j", "-4", "route", "show", "default"]))
    route = next(item for item in route if item["dev"] == "eth0")
    host = ipaddress.IPv4Address(route["gateway"])
    addresses = json.loads(subprocess.check_output(["ip", "-j", "-4", "address", "show", "eth0"]))
    iface = ipaddress.IPv4Interface(next(
        f"{a['local']}/{a['prefixlen']}" for a in addresses[0]["addr_info"]
        if a["family"] == "inet"
    ))
    rfc1918 = [ipaddress.ip_network(i) for i in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")]
    if host not in iface.network or not any(host in n and iface.ip in n for n in rfc1918):
        raise RuntimeError("The Windows host must be the private WSL NAT gateway.")
    return str(host), str(iface.ip)


def get_parameters(path):
    with path.open(encoding="utf-8-sig") as f:
        return {row[0]: float(row[1]) for row in csv.reader(f) if row and not row[0].startswith("#")}


def save_clock_evidence(repo, run, commit):
    """Record the clock implementation of the exact checked-out SITL source."""
    names = {
        "AP_InertialSensor/AP_InertialSensor_SITL.cpp": ("generate_gyro(", "next_gyro_sample", "gyro_sample_hz", "register_gyro", "timer_update"),
        "AP_InertialSensor/AP_InertialSensor.cpp": ("AP_InertialSensor_SITL", "SITL::", "gyro_sample_hz", "INS_SITL_SENSOR"),
        "AP_InertialSensor/AP_InertialSensor_SITL.h": ("INS_SITL_SENSOR", "gyro_sample_hz"),
        "AP_InertialSensor/AP_InertialSensor_Backend.cpp": ("_gyro_filter[", "_gyro_raw_sample_rates", "set_cutoff_frequency", "gyro_rate =", "sensor_rate", "constrain_float(rate"),
        "Filter/LowPassFilter2p.cpp": ("sample_freq", "cutoff_freq"),
        "SITL/SIM_JSON.cpp": ("frame_counter", "timestamp", "frame_rate"),
    }
    lines = ["SITL source " + commit]
    for header in (repo / "libraries/AP_InertialSensor").glob("*.h"):
        relative = str(header.relative_to(repo / "libraries"))
        if relative not in names and b"INS_SITL_SENSOR" in header.read_bytes():
            names[relative] = ("INS_SITL_SENSOR",)
    for name, patterns in names.items():
        source = repo / "libraries" / name
        if not source.is_file():
            lines.append("Missing file " + name)
            continue
        content = source.read_bytes()
        lines.append(f"\n{name}  SHA256 {hashlib.sha256(content).hexdigest()}")
        text = content.decode("utf-8", errors="replace").splitlines()
        indices = {i for j, line in enumerate(text) if any(p in line for p in patterns)
                   for i in range(max(0, j-2), min(len(text), j+4))}
        lines.extend(f"{i+1:5d}  {text[i]}" for i in sorted(indices))
    (run / "sitl_sensor_clock.txt").write_text("\n".join(lines)+"\n", encoding="utf-8")


def clamp(value, lower, upper):
    return min(max(value, lower), upper)


def rc_us(demand, params, channel):
    scaled = -demand if params[f"RC{channel}_REVERSED"] else demand
    trim = params[f"RC{channel}_TRIM"]
    endpoint = params[f"RC{channel}_MAX"] if scaled >= 0 else params[f"RC{channel}_MIN"]
    return round(trim + abs(scaled) * (endpoint - trim))


def ap_identity(pid):
    return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[19]


def stop_owned(run):
    link_file = run / "tracking_link.json"
    if not link_file.exists():
        return
    info = json.loads(link_file.read_text(encoding="utf-8"))
    pid = info["runner_pid"]
    try:
        if ap_identity(pid) == info["runner_start_ticks"] and Path(f"/proc/{pid}/cwd").samefile(run):
            os.kill(pid, signal.SIGTERM)
    except (FileNotFoundError, ProcessLookupError):
        pass


class Tracking:
    def __init__(self, run, settings, params):
        self.run = run
        self.s = settings
        self.p = params
        self.targets = list(csv.DictReader((run / "command_schedule.csv").open(encoding="utf-8")))
        self.trim_pitch = settings["trim_pitch_deg"]
        self.previous_pwm = None
        self.start_t = None
        self.terminal = None
        self.mode = None
        self.armed = False
        self.latest = {}
        self.recent = deque(maxlen=151)
        self.last_sent_mode = -100.0
        self.last_gcs_heartbeat = -100.0
        self.last_fdm = 0
        self.now = 0.0
        self.mav_peer = None
        self.mav = None

    def status(self, state, reason, extra=None):
        body = {
            "status": state, "stop_reason": reason, "model_time_s": self.now,
            "actual_warmup_s": self.start_t, "mode_number": self.mode, "armed": self.armed,
        }
        if extra:
            body.update(extra)
        write_json(self.run / "tracking_status.json", body)

    def terminal_status(self, state, reason, extra=None):
        if self.terminal is None:
            self.terminal = state
            self.status(state, reason, extra)
            (self.run / "tracking_stop.flag").touch()

    def mav_message(self, data, peer):
        if peer[0] != LOOPBACK or self.mav_peer not in (None, peer):
            return
        for msg in self.mav.parse_buffer(data) or []:
            if msg.get_srcSystem() != int(self.p["MAV_SYSID"]) or msg.get_srcComponent() != 1:
                continue
            if msg.get_type() == "HEARTBEAT":
                self.mav_peer = peer
                self.mode = int(msg.custom_mode)
                self.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.latest["HEARTBEAT"] = self.now
            elif self.mav_peer == peer:
                self.latest[msg.get_type()] = msg

    def mav_send(self):
        if self.mav_peer is None:
            return
        if self.now - self.last_gcs_heartbeat >= 0.9:
            self.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.last_gcs_heartbeat = self.now
        if self.now >= 3.0 and self.mode != 5 and self.now - self.last_sent_mode >= 0.8:
            self.mav.set_mode_send(int(self.p["MAV_SYSID"]), mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 5)
            self.last_sent_mode = self.now

    def gate(self, angles, rates, airspeed, vz):
        self.recent.append((angles[0], angles[1], rates[0], rates[1], rates[2], airspeed, vz))
        if len(self.recent) < self.recent.maxlen:
            return False, {"note": "waiting for 3 s of consecutive feedback"}
        cols = list(zip(*self.recent))
        max_roll = max(abs(x) for x in cols[0])
        max_pitch_error = max(abs(x - self.trim_pitch) for x in cols[1])
        max_rate = max(abs(x) for c in cols[2:5] for x in c)
        speed = cols[5]
        drift = abs(speed[-1] - speed[0])
        rms_vz = math.sqrt(sum(x*x for x in cols[6])/len(cols[6]))
        state = {
            "window_s": 3, "max_abs_roll_deg": max_roll,
            "max_abs_pitch_error_deg": max_pitch_error, "max_abs_body_rate_deg_s": max_rate,
            "airspeed_min_mps": min(speed), "airspeed_max_mps": max(speed),
            "airspeed_change_mps": drift, "rms_vertical_speed_mps": rms_vz,
            "mode": self.mode, "armed": self.armed,
        }
        fresh = self.now - self.latest.get("HEARTBEAT", -100) < 2.5
        speed_ok = max(abs(v-self.s["initial_airspeed_mps"]) for v in speed) <= 1.5
        passed = (fresh and self.mode == 5 and self.armed and max_roll <= 3
                  and max_pitch_error <= 3 and max_rate <= 9 and speed_ok
                  and drift <= 0.5 and rms_vz <= 1.2)
        return passed, state

    def map_frame(self, data, trace):
        frame = json.loads(data)
        # Native bridge seeds JSON at h at Simulink t=0, then increments by h.
        h = self.s["step_s"]
        native_t = float(frame["timestamp"])
        tick = round(native_t / h) - 1
        if tick != self.last_fdm or abs(native_t-(tick+1)*h) > 1e-5:
            raise RuntimeError(f"JSON time discontinuity at native={native_t}, expected packet {self.last_fdm}")
        self.last_fdm += 1
        self.now = round(tick*h, 9)
        angles = [math.degrees(x) for x in frame["attitude"]]
        rates = [math.degrees(x) for x in frame["imu"]["gyro"]]
        va = frame["airspeed"]
        vn, ve, vd = frame["velocity"]
        roll, pitch, yaw = frame["attitude"]
        alpha = math.degrees(math.atan2(
            (math.sin(roll)*math.sin(yaw)+math.cos(roll)*math.cos(yaw)*math.sin(pitch))*vn
            +(-math.sin(roll)*math.cos(yaw)+math.cos(roll)*math.sin(yaw)*math.sin(pitch))*ve
            + math.cos(roll)*math.cos(pitch)*vd,
            math.cos(pitch)*math.cos(yaw)*vn+math.cos(pitch)*math.sin(yaw)*ve-math.sin(pitch)*vd))
        beta = math.degrees(math.asin(clamp((
            (-math.cos(roll)*math.sin(yaw)+math.sin(roll)*math.cos(yaw)*math.sin(pitch))*vn
            +(math.cos(roll)*math.cos(yaw)+math.sin(roll)*math.sin(yaw)*math.sin(pitch))*ve
            +math.sin(roll)*math.cos(pitch)*vd)/max(va,1e-9),-1,1)))
        altitude = self.s["initial_altitude_m"] - frame["position"][2]
        limits = self.s["safety"]
        failed = []
        checks = {
            "airspeed_mps": (va, limits["airspeed_min_mps"], limits["airspeed_max_mps"]),
            "roll_deg": (angles[0], -limits["roll_abs_max_deg"], limits["roll_abs_max_deg"]),
            "pitch_deg": (angles[1], limits["pitch_min_deg"], limits["pitch_max_deg"]),
            "alpha_deg": (alpha, self.s["alpha_min_deg"], self.s["alpha_max_deg"]),
            "beta_deg": (beta, -limits["sideslip_abs_max_deg"], limits["sideslip_abs_max_deg"]),
            "altitude_m": (altitude, limits["altitude_min_m"], math.inf),
            "maximum_body_rate_deg_s": (max(abs(x) for x in rates), 0, limits["angular_rate_abs_max_deg_s"]),
        }
        for name, (value, lower, upper) in checks.items():
            if not lower <= value <= upper:
                failed.append(name)
        if failed and self.now >= 2:
            self.terminal_status("envelope_violation", ", ".join(failed), {
                "failed_values": {k: checks[k][0] for k in failed},
            })

        if self.start_t is None and self.terminal is None:
            warm_ready, evidence = self.gate(angles, rates, va, vd)
            if self.now >= self.s["warmup_s"] and warm_ready:
                self.start_t = self.now
                self.status("running", "", {"warmup_gate": evidence})
                write_json(self.run / "warmup_gate.json", {"pass": True, **evidence})
            elif self.now >= self.s["max_warmup_s"]:
                self.terminal_status("warmup_failed", "Trim/FBWA state did not satisfy the startup gate.", evidence)
                write_json(self.run / "warmup_gate.json", {"pass": False, **evidence})

        formal = None
        request_roll, request_pitch = 0.0, self.trim_pitch
        if self.start_t is not None:
            formal = round(self.now-self.start_t, 9)
            request = self.targets[min(round(formal/h), len(self.targets)-1)]
            request_roll = float(request["request_roll_deg"])
            request_pitch = float(request["request_pitch_deg"])
            if formal >= self.s["duration_s"]:
                self.terminal_status("complete", "Requested simulation duration reached.")
            elif self.mode != 5 or not self.armed or self.now-self.latest.get("HEARTBEAT", -100)>2.5:
                self.terminal_status("mode_dropout", "FBWA mode/arming was not maintained.")

        params = self.p
        # FBWA uses raw trim-referenced asymmetric RC. It subtracts a
        # throttle-dependent pitch term read from the prior control cycle.
        # Infer the prior scaled throttle from the native servo PWM and its
        # configured linear throttle channel; verify target later via ATT.
        pwm = self.previous_pwm
        previous_throttle_pct = 0 if pwm is None else int(clamp(
            (pwm-params["SERVO3_MIN"])/(params["SERVO3_MAX"]-params["SERVO3_MIN"])*100,0,100))
        if params["SERVO3_REVERSED"]:
            previous_throttle_pct = 100-previous_throttle_pct
        cruise = params["TRIM_THROTTLE"]
        compensation = params["STAB_PITCH_DOWN"] * max(0, cruise-previous_throttle_pct) / cruise
        raw_pitch = request_pitch + compensation
        pitch_limit = params["PTCH_LIM_MAX_DEG"] if raw_pitch >= 0 else -params["PTCH_LIM_MIN_DEG"]
        pitch_input = raw_pitch / pitch_limit
        roll_input = request_roll / params["ROLL_LIMIT_DEG"]
        if abs(pitch_input) > 1.000001:
            self.terminal_status("command_unreachable", "Requested pitch plus active throttle compensation exceeds RC authority.", {
                "request_pitch_deg": request_pitch, "raw_pitch_deg": raw_pitch, "compensation_deg": compensation
            })
        frame["rc"]["rc_1"] = rc_us(roll_input, params, 1)
        frame["rc"]["rc_2"] = rc_us(clamp(pitch_input,-1,1), params, 2)
        original_throttle_rc = frame["rc"]["rc_3"]
        if "native_rate_hz" in self.s:
            # Preserve throttle fraction and neutral rudder across the RC calibration change.
            frac = clamp((original_throttle_rc-1000.)/1000.,0.,1.)
            if params['RC3_REVERSED']:
                frac=1.-frac
            frame['rc']['rc_3']=round(params['RC3_MIN']+frac*(params['RC3_MAX']-params['RC3_MIN']))
            frame['rc']['rc_4']=int(params['RC4_TRIM'])
        speed_probe = self.s.get("throttle_speed_probe")
        speed_reference = self.s["initial_airspeed_mps"]
        if speed_probe is not None:
            speed_reference = speed_probe["reference_mps"]
            # Same formula and clamp as the Simulink bridge, at the same
            # feedback sample; change only the reference supplied to it.
            fraction = clamp(speed_probe["trim_fraction"] + speed_probe["gain_per_mps"]
                             * (speed_reference - va), 0, 1)
            frame["rc"]["rc_3"] = speed_probe["min_us"] + fraction * (
                speed_probe["max_us"] - speed_probe["min_us"])
        trace.writerow([self.now, native_t, formal, request_roll, request_pitch, self.mode, int(self.armed),
                        frame["rc"]["rc_1"], frame["rc"]["rc_2"], frame["rc"]["rc_3"],
                        previous_throttle_pct, compensation, va, alpha, beta, altitude,
                        ";".join(failed), original_throttle_rc, speed_reference])
        # Preserve the bridge's first leading newline: native JSON parser
        # requires one delimiter on the very first frame and retains later.
        leading = b"\n" if data.startswith(b"\n") else b""
        return leading + json.dumps(frame, separators=(",", ":")).encode() + b"\n"


class MavOutput:
    def __init__(self, sim, sock):
        self.sim = sim
        self.sock = sock

    def write(self, data):
        if self.sim.mav_peer is not None:
            self.sock.sendto(data, self.sim.mav_peer)


def start(run):
    if Path.cwd() != run:
        os.chdir(run)
    s = json.loads((run / "link_config.json").read_text(encoding="utf-8"))
    repo = Path.home() / "ardupilot-v5_1"
    commit = subprocess.check_output(["git", "-C", str(repo), "rev-parse", "HEAD"], text=True).strip()
    if commit != s["commit"]:
        raise RuntimeError(f"Expected {s['commit']}, found {commit}")
    if subprocess.check_output(["git", "--no-optional-locks", "-C", str(repo),
                                "status", "--porcelain", "--untracked-files=no"]):
        raise RuntimeError("The pinned firmware source has tracked changes.")
    binary = repo / s["binary_relative_path"]
    if "native_rate_hz" in s:
        save_clock_evidence(repo, run, commit)
    host, guest = link_addresses()
    for marker in ("eeprom.bin", "logs", "tracking_link.json"):
        if (run / marker).exists():
            raise RuntimeError(f"Existing run state: {marker}")

    # Two dedicated endpoints on opposite ends of the same WSL-only NAT link.
    # UDP connect filters incoming datagrams by the exact virtual host and port.
    with (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as plant,
          socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as firmware,
          socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as mav,
          socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as spare_mav1,
          socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as spare_mav2,
          selectors.DefaultSelector() as selector,
          (run / "sitl_console.log").open("wb") as console,
          (run / "native_link.csv").open("w", newline="", encoding="utf-8") as native_log,
          ((run / "native_timing.csv").open("w", newline="", encoding="utf-8")
           if s.get("record_native_timing") else nullcontext()) as timing_log,
          (run / "tracking_command_trace.csv").open("w", newline="", encoding="utf-8") as log):
        plant.bind((guest, 0))
        link_port = plant.getsockname()[1]
        plant.connect((host, link_port))
        firmware.bind((LOOPBACK, 0))
        mav.bind((LOOPBACK, 0))
        spare_mav1.bind((LOOPBACK, 0))
        spare_mav2.bind((LOOPBACK, 0))
        mav_port = mav.getsockname()[1]
        sim = Tracking(run, s, get_parameters(run / "parameter_snapshot.param"))
        native = NativeLink(s,sim.p,csv.writer(native_log),
                            csv.writer(timing_log) if timing_log else None) if 'native_rate_hz' in s else None
        sim.mav = mavlink.MAVLink(MavOutput(sim, mav), srcSystem=GCS_ID, srcComponent=190)
        sim.mav.robust_parsing = True
        argv = [str(binary), "--model", "JSON:127.0.0.1", "--sim-port-out", str(firmware.getsockname()[1]),
                "--rc-in-port", str(link_port), "--irlock-port", str(link_port),
                "--rate", str(s.get("native_rate_hz",round(1/s["step_s"]))), "--speedup", str(s["speedup"]),
                "--defaults", str(run / "parameter_snapshot.param"), "--wipe",
                "--home", ",".join(str(x) for x in s["home"])]
        # Only self-hosted MAVLink. No serial devices, GCS forwarding or TCP.
        argv.extend(["--serial0",f"udpclient:127.0.0.1:{mav_port}",
                     "--serial1",f"udpclient:127.0.0.1:{spare_mav1.getsockname()[1]}",
                     "--serial2",f"udpclient:127.0.0.1:{spare_mav2.getsockname()[1]}"])
        with subprocess.Popen(argv, cwd=run, stdin=subprocess.DEVNULL, stdout=console,
                              stderr=subprocess.STDOUT, start_new_session=True) as process:
            def shutdown(_number, _frame):
                nonlocal stopping
                stopping = True

            stopping = False
            signal.signal(signal.SIGTERM, shutdown)
            signal.signal(signal.SIGINT, shutdown)
            try:
                write_json(run / "tracking_link.json", {
                    "runner_pid": os.getpid(), "runner_start_ticks": ap_identity(os.getpid()),
                    "sitl_pid": process.pid, "windows_virtual_ip": host, "wsl_virtual_ip": guest,
                    "transport_port": link_port, "mavlink_loopback_port": mav_port,
                    "commit": commit, "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
                    "command": argv, "cwd": str(run),
                })
                trace = csv.writer(log)
                trace.writerow(["model_time_s","json_time_s","formal_time_s","request_roll_deg",
                                "request_pitch_deg","mode_number","armed","roll_rc_us","pitch_rc_us",
                                "throttle_rc_us","inferred_previous_throttle_pct","pitch_compensation_deg",
                                "feedback_airspeed_mps","feedback_alpha_deg","feedback_beta_deg",
                                "feedback_altitude_m","envelope_failure",
                                "original_throttle_rc_us","applied_speed_reference_mps"])
                for channel, tag in ((plant,"plant"), (firmware,"servo"), (mav,"mav")):
                    selector.register(channel, selectors.EVENT_READ, tag)
                selector.register(spare_mav1, selectors.EVENT_READ, "discard")
                selector.register(spare_mav2, selectors.EVENT_READ, "discard")
                firmware_peer = None
                pending_plant_bytes = b""
                final_wall = None
                last_plant_wall = time.monotonic()
                while process.poll() is None and not stopping:
                    for key, _ in selector.select(0.2):
                        if key.data == "mav":
                            sim.mav_message(*mav.recvfrom(65535))
                        elif key.data == "discard":
                            key.fileobj.recv(65535)
                        elif key.data == "servo":
                            packet, peer = firmware.recvfrom(4096)
                            if peer[0] != LOOPBACK or firmware_peer not in (None, peer):
                                continue
                            if len(packet) != SERVO.size or struct.unpack_from("<H", packet)[0] != 18458:
                                continue
                            firmware_peer = peer
                            if native:
                                outer,subframe=native.reply(packet)
                                if subframe is not None:
                                    firmware.sendto(subframe,firmware_peer)
                                if outer is None:
                                    continue
                            sim.previous_pwm = SERVO.unpack(packet)[5]
                            try:
                                plant.send(outer if native else packet)
                            except ConnectionRefusedError:
                                # Before MATLAB binds, Windows may reject the
                                # native initial packet; firmware will resend.
                                pass
                            if sim.terminal is not None and final_wall is None:
                                # Forward the servo reply corresponding to
                                # the terminal frame, then quit on deadline.
                                final_wall = time.monotonic()
                        elif firmware_peer is not None:
                            try:
                                data = plant.recv(65535)
                            except ConnectionRefusedError:
                                continue
                            pending_plant_bytes += data
                            if len(pending_plant_bytes) > 16384:
                                raise RuntimeError("Overlong or unterminated MATLAB JSON frame.")
                            # R2024b datagram UDP can split uint8 writes above
                            # its 512-byte OutputDatagramSize. Reassemble by
                            # the same newline framing the original applies.
                            while b"\n" in pending_plant_bytes:
                                row, pending_plant_bytes = pending_plant_bytes.split(b"\n", 1)
                                if not row:
                                    continue
                                first = b"\n" if sim.last_fdm == 0 else b""
                                adapted=sim.map_frame(first + row + b"\n", trace)
                                firmware.sendto(native.submit(adapted) if native else adapted, firmware_peer)
                                last_plant_wall = time.monotonic()
                                sim.mav_send()
                                if sim.now % 1 < 0.02 or sim.terminal:
                                    log.flush()
                    if final_wall is not None and time.monotonic()-final_wall > 0.6:
                        break
                    timeout = 60 if sim.last_fdm else 180
                    if final_wall is None and time.monotonic()-last_plant_wall > timeout:
                        sim.terminal_status("link_error", f"No MATLAB JSON for {timeout} wall seconds.")
                        break
                if process.poll() is not None and not stopping and sim.terminal is None:
                    raise RuntimeError(f"ArduPlane exited unexpectedly with status {process.returncode}.")
            except InterruptedError:
                pass
            except Exception as e:
                sim.terminal_status("link_error", str(e))
                raise
            finally:
                kill_used = False
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(4)
                    except subprocess.TimeoutExpired:
                        kill_used = True
                        process.kill()
                        process.wait(4)
                write_json(run / "tracking_cleanup.json", {"owned_sitl_pid": process.pid,
                                                            "child_reaped": True,
                                                            "forced_after_timeout": kill_used,
                                                            "returncode": process.returncode})


def main():
    action, path = sys.argv[1:]
    run = Path(path).resolve(strict=True)
    if action == "start":
        start(run)
    elif action == "stop":
        stop_owned(run)
    else:
        raise ValueError(action)


if __name__ == "__main__":
    main()
