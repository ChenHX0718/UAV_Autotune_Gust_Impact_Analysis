"""Portable X6 Pro aileron experiment. No full flight log or previous campaign required."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd

from x6pro_report import EV, WINDOWS, JsonClock, first_negative_ms, read_imu, rms, series
from x6pro_parameters import ROOT
from x6pro_tau import (TAUS, actuator_peaks, check_motion, read, run_path,
                       summarize, verify_run)

BASE = ROOT / "baselines" / "x6pro_turn"
PROFILE = ROOT / "configs" / "x6pro_controller.param"
PUBLISHED = ROOT / "reports" / "aileron_tau_20261218"
ORIGIN, START, END = WINDOWS["turn"]
TRACE = ["time_s", "model_time_s", "aileron_left_pwm_us", "aileron_right_pwm_us",
         "aileron_left_deg", "aileron_right_deg"]
LINK = ["json_timestamp_s", "C1", "C5"]
SIGNALS = {"imup": "IMU0.GyrX_deg_s", "roll": "ATT.Roll_deg", "cmd": "ATT.DesRoll_deg"}


def digest(file):
    # A Windows checkout may translate text to CRLF. Binary arrays stay byte-exact.
    raw = file.read_bytes()
    if file.suffix != ".npz":
        raw = raw.replace(b"\r\n", b"\n")
    return hashlib.sha256(raw).hexdigest()


def write_json(file, obj):
    file.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def controls():
    frame = pd.read_csv(PROFILE, names=["Name", "Value"], comment="#")
    return dict(zip(frame.Name, frame.Value))


def portable_config(run):
    """Keep the input used by tracking_execute, excluding local paths and unused telemetry."""
    config = read(run / "config.json")
    keys = ("name", "profile", "suite", "warmup_s", "duration_s", "initial",
            "plot_live", "save_results", "command")
    result = {k: config[k] for k in keys}
    result["replay"] = {k: config["replay"][k] for k in (
        "output_label", "flight_replay_origin_time_us", "flight_start_time_us",
        "flight_end_time_us", "preroll_s", "simulation_end_hold_s", "scheduling")}
    return result


def command_table(config):
    cmd = config["command"]
    t = np.arange(round(config["duration_s"] * 50) + 1) / 50
    i = np.searchsorted(cmd["time_s"], t, side="right") - 1
    if i[0] != 0 or np.any(np.diff(cmd["time_s"]) <= 0) or cmd["interpolation"] != "previous":
        raise ValueError("Unexpected command timing")
    return np.column_stack([t, np.array(cmd["roll_deg"])[i], np.array(cmd["pitch_deg"])[i]])


def capture(run, tau, params, config):
    """Extract only simulation channels used by the sweep, preserving native sampling."""
    rec = read(run / "run_record.json")
    warmup = rec["actual_warmup_s"]
    if (rec["status"] != "complete" or not rec["dataflash_export_pass"]
            or not rec["critical_parameter_readback_pass"] or not rec["flight_parameters_verified"]
            or rec["native_rate_readback"] != 1000 or rec["gyro_filter_hz"] != 20
            or rec["formal_metric_coverage"] != 1 or rec["packet_invalid"] or rec["packet_dropped"]
            or rec.get("aileron_tau_ms", 35) != tau or warmup != config["warmup_s"]):
        raise ValueError(f"Invalid closed-loop run: {run}")
    schedule = pd.read_csv(run / "command_schedule.csv").to_numpy()
    np.testing.assert_allclose(schedule, command_table(config), rtol=0, atol=1e-10)
    for file in ("parameter_readback.csv", "internal_PARM.csv"):
        values = pd.read_csv(run / file).groupby("Name").Value.last()
        for name, target in {**params, "SIM_RATE_HZ": 1000}.items():
            if not np.isclose(values.get(name, np.nan), target, rtol=1e-6, atol=1e-6):
                raise ValueError(f"{file}: unexpected {name} in {run}")
    trace = pd.read_csv(run / "trace.csv")
    native = pd.read_csv(run / "native_link.csv")
    link = native.drop_duplicates("model_frame", keep="last")
    feedback = pd.read_csv(run / "feedback_trace.csv")
    if (len(trace) != len(feedback) or len(link) != len(trace) + 1
            or not np.array_equal(link.model_frame, np.arange(len(link)))
            or not (np.diff(link.native_frame) == 20).all()
            or not (link.iloc[1:].native_rate_field == 1000).all()):
        raise ValueError(f"Native frame or clock mismatch: {run}")
    np.testing.assert_allclose(trace.model_time_s, feedback.sim_time_s, rtol=0, atol=1e-7)
    rate = np.degrees(feedback.gyro_x_rad_s)
    np.testing.assert_allclose(trace.roll_rate_deg_s, rate, rtol=0, atol=1e-5)
    clock = JsonClock(run, 1000)
    offset = ORIGIN - warmup
    imu = read_imu(run / "logs" / "00000001.BIN")
    att = pd.read_csv(run / "internal_ATT.csv")
    ti = clock(imu[:, 0]) + offset - .02
    ta = clock(att.TimeUS / 1e6) + offset - .02
    # Outside samples are included only to bracket the two window boundaries.
    def trim(t, *ys):
        return np.column_stack([t, *ys])[(t >= START - .08) & (t <= END + .08)]
    arrays = dict(trace=trace[TRACE].to_numpy(), link=link[LINK].to_numpy(),
                  imu=trim(ti, imu[:, 1]), attitude=trim(ta, att.Roll, att.DesRoll),
                  plant=trim(feedback.sim_time_s + offset, rate))
    if "aileron_limits_deg" in rec:
        arrays["aileron_limits_deg"] = np.asarray(rec["aileron_limits_deg"], dtype=float)
    return arrays


def read_list(campaign):
    lines = (campaign / "tau_runs.txt").read_text(encoding="utf-8-sig").splitlines()
    runs = [None if s.strip() == "archive:35" else run_path(campaign, s)
            for s in lines if s.strip()]
    if len(runs) != 4 or len(set(runs)) != 4 or None in runs[1:]:
        raise ValueError("Expected four unique ordered runs in tau_runs.txt")
    return runs


def settings_digest(run):
    """Compare archived and live cases without saving local run records or paths."""
    initial = read(run / "initial_conditions.json")
    initial.pop("actuator_time_constant_s", None)
    initial.pop("aileron_tau_ms", None)
    common = [initial, read(run / "link_config.json"), digest(run / "parameter_snapshot.param")]
    return hashlib.sha256(json.dumps(common, sort_keys=True).encode()).hexdigest()


def same_inputs(actual, expected):
    # JSON decoders on different MATLAB releases can differ by a final decimal place.
    if isinstance(expected, dict):
        return actual.keys() == expected.keys() and all(
            same_inputs(actual[k], v) for k, v in expected.items())
    if isinstance(expected, (float, list)):
        return np.shape(actual) == np.shape(expected) and np.allclose(
            actual, expected, rtol=0, atol=1e-11)
    return actual == expected


def extract(campaign, destination):
    """Explicit maintenance operation, never overwrite the checked-in reference."""
    runs = read_list(campaign)
    if not runs[0]:
        raise ValueError("Extraction requires all four original simulations")
    config = portable_config(runs[0])
    params = controls()
    rec = read(runs[0] / "run_record.json")
    meta = dict(commit=rec["sitl"]["commit"], binary_sha256=rec["sitl"]["binary_sha256"],
                controller_sha256=digest(PROFILE), settings_sha256=settings_digest(runs[0]),
                samples_sha256=digest(PUBLISHED / "turn_tau_samples.csv"), cases={})
    destination.mkdir(parents=True, exist_ok=False)
    write_json(destination / "config.json", config)
    meta["config_sha256"] = digest(destination / "config.json")
    for tau, run in zip(TAUS, runs):
        verify_run(runs[0], run, tau)
        arrays = capture(run, tau, params, config)
        check_motion(pd.DataFrame(arrays["trace"], columns=TRACE), tau, START-ORIGIN, END-ORIGIN,
                     limits_deg=arrays.get("aileron_limits_deg"))
        file = destination / f"{tau}ms.npz"
        np.savez_compressed(file, **arrays)
        meta["cases"][str(tau)] = dict(name=run.name, sha256=digest(file))
    write_json(destination / "manifest.json", meta)


def check_baseline():
    meta = read(BASE / "manifest.json")
    if (read(ROOT.parent / "config" / "project.json")["ardupilot"]["commit"] != meta["commit"]
            or digest(PROFILE) != meta["controller_sha256"]
            or digest(PUBLISHED / "turn_tau_samples.csv") != meta["samples_sha256"]
            or digest(BASE / "config.json") != meta["config_sha256"]):
        raise ValueError("The firmware revision, controller, flight comparison file or command inputs changed")
    for tau in TAUS:
        if digest(BASE / f"{tau}ms.npz") != meta["cases"][str(tau)]["sha256"]:
            raise ValueError(f"Damaged {tau} ms archive")
    return meta, read(BASE / "config.json")


def flight_reference():
    # Only use the previously published flight samples, never historical simulation results.
    df = pd.read_csv(PUBLISHED / "turn_tau_samples.csv", dtype={"case": str})
    flight = df[df.case == "F"]
    result = {k: flight.loc[flight.signal == sig, ["flight_clock_s", "value"]].to_numpy()
              for k, sig in SIGNALS.items()}
    for t, y in (v.T for v in result.values()):
        validate_grid(t)
        if not np.isfinite(y).all():
            raise ValueError("Invalid flight values")
    if abs(first_negative_ms(*result["cmd"].T)) > .001:
        raise ValueError("Flight reversal time changed")
    return {k: v.tolist() for k, v in result.items()}


def validate_grid(t):
    if (len(t) < 2 or t[0] > START + .081 or t[-1] < END - .081
            or not np.all((np.diff(t) > 0) & (np.diff(t) <= .081))):
        raise ValueError("Missing or unordered samples in turn window")


def analyze(tau, name, arrays, flight, warmup):
    trace = pd.DataFrame(arrays["trace"], columns=TRACE)
    link = pd.DataFrame(arrays["link"], columns=LINK)
    left, right = check_motion(trace, tau, START-ORIGIN, END-ORIGIN,
                               limits_deg=arrays.get("aileron_limits_deg"))
    peaks = actuator_peaks(trace, link, warmup, ORIGIN, EV)
    ti, imup = arrays["imu"].T
    ta, roll, cmd = arrays["attitude"].T
    tp, p = arrays["plant"].T
    for t in (ti, ta, tp):
        validate_grid(t)
    signals = {k: series(t, y, START, END) for k, t, y in
               (("imup", ti, imup), ("roll", ta, roll), ("cmd", ta, cmd))}
    plant = np.array(series(tp, p, START, END))
    event = plant[(plant[:, 0] >= EV) & (plant[:, 0] <= EV + 3)]
    when, low = event[event[:, 1].argmin()]
    stats = dict(p_min=low, p_min_time=when-EV, target_negative_ms=first_negative_ms(*np.array(signals["cmd"]).T))
    for key, label, t, y in (("imup", "imup_vs_flight", ti, imup), ("roll", "roll", ta, roll)):
        ft, fy = np.asarray(flight[key]).T
        if t[0] > ft[0] or t[-1] < ft[-1]:
            raise ValueError(f"Missing boundary samples for {key}")
        sim = np.interp(ft, t, y) if key == "imup" else y[np.searchsorted(t, ft, side="right") - 1]
        err = sim - fy
        stats[label + "_rmse"] = rms(err)
        stats[label + "_3s_rmse"] = rms(err[(ft >= EV) & (ft <= EV + 3)])
    return tau, name, signals, stats, left, right, peaks


def reproduce(campaign=None):
    meta, cfg = check_baseline()
    flight = flight_reference()
    params = controls()
    runs = read_list(campaign) if campaign else [None] * 4
    if campaign and (campaign / "runs.txt").exists():
        raise ValueError("Choose a separate tau campaign to preserve the original X6 Pro report")
    out = campaign or ROOT / "results" / datetime.now().strftime("tau_offline_%Y%m%d_%H%M%S_%f")
    cases = []
    binary = meta["binary_sha256"]
    if runs[0]:
        binary = read(runs[0] / "run_record.json")["sitl"]["binary_sha256"]
    for tau, run in zip(TAUS, runs):
        if run is None:
            with np.load(BASE / f"{tau}ms.npz", allow_pickle=False) as archive:
                arrays = dict(archive)
            name = meta["cases"][str(tau)]["name"]
        else:
            fw = read(run / "run_record.json")["sitl"]
            if fw["commit"] != meta["commit"] or fw["binary_sha256"] != binary:
                raise ValueError("Mixed firmware builds. Run all four cases with reuseArchived35=false.")
            if runs[0]:
                verify_run(runs[0], run, tau)
            else:
                verify_run(runs[1], run, tau, reference_tau=50)
                if settings_digest(run) != meta["settings_sha256"]:
                    raise ValueError("Archive mismatch. Run all four with reuseArchived35=false.")
            if not same_inputs(portable_config(run), cfg):
                raise ValueError(f"Initial condition or command mismatch in {run}")
            arrays = capture(run, tau, params, cfg)
            name = run.name
        cases.append(analyze(tau, name, arrays, flight, cfg["warmup_s"]))
    out.mkdir(parents=True, exist_ok=bool(campaign))
    data = {"F": flight, "X": cases[0][2]}
    result = summarize(out, data, cases, EV, WINDOWS["turn"])
    mode = ("离线重算" if not campaign else
            "四组重新仿真" if runs[0] else "归档基准与三组重新仿真")
    payload = dict(turn=data, tau=result, parameter_count=len(params), mode=mode)
    page = Path(__file__).with_name("x6pro_tau.html.in").read_text(encoding="utf-8")
    embedded = json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    html = page.replace("@@DATA@@", embedded)
    (out / "turn_tau.html").write_text(html, encoding="utf-8")
    write_json(out / "provenance.json", dict(mode=mode, commit=meta["commit"],
               binary_sha256=binary, same_binary_as_archive=(binary == meta["binary_sha256"]),
               runs=[case[1] for case in cases]))
    print(out / "turn_tau.html")
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--campaign", type=Path, help="New campaign with relative tau_runs.txt entries")
    action.add_argument("--extract", nargs=2, type=Path, metavar=("ORIGINAL_CAMPAIGN", "NEW_DIRECTORY"))
    action.add_argument("--check", action="store_true", help="Check dependencies without creating output")
    args = parser.parse_args()
    if args.extract:
        extract(*[p.resolve() for p in args.extract])
    elif args.check:
        check_baseline()
        flight_reference()
        print("OK: baseline and flight comparison samples")
    else:
        reproduce(args.campaign.resolve() if args.campaign else None)
