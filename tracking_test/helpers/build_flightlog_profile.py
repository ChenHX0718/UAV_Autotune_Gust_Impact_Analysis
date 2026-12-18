"""Build the limited controller profile from time-effective DataFlash PARM rows."""

import argparse
import csv
import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path


def read_records(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def read_project_defaults(path):
    with path.open(encoding="utf-8-sig") as stream:
        pairs = [line.split(",") for line in stream if line.strip() and not line.startswith("#")]
    return {name.strip(): float(value) for name, value in pairs}


def firmware_metadata(path):
    params = {}
    for item in ET.parse(path).iter("param"):
        name = item.attrib["name"].split(":")[-1]
        params.setdefault(name, {field.attrib["name"]: field.text for field in item.findall("field")})
    return params


def allowed_controller_parameters():
    rate_names = ("P", "I", "D", "FF", "IMAX", "FLTT", "FLTE", "FLTD", "SMAX")
    return (
        {f"{axis}_RATE_{name}" for axis in ("RLL", "PTCH") for name in rate_names}
        | {"RLL2SRV_TCONST", "RLL2SRV_RMAX", "PTCH2SRV_TCONST",
           "PTCH2SRV_RMAX_UP", "PTCH2SRV_RMAX_DN", "SCALING_SPEED"}
    )


def excluded_reason(name):
    if name.startswith(("RC", "SERVO", "ROLL_LIMIT", "PTCH_LIM", "STAB_PITCH", "TRIM_THROTTLE")):
        return "保留工程的指令映射、限幅与舵机接口"
    if name == "PTCH_TRIM_DEG" or name == "KFF_THR2PTCH":
        return "保留工程俯仰输入与补偿，避免改变共同姿态指令"
    if name.startswith(("YAW", "KFF_RDDRMIX", "TECS")):
        return "保留工程偏航耦合及外环控制"
    if name.startswith(("AIRSPEED_", "ARSPD_", "AHRS", "INS", "EK2", "EK3")):
        return "保留工程空速/传感器/估计器配置"
    if name.startswith(("AUTOTUNE", "TUNE")):
        return "保持参数固定，禁用调参流程"
    return "不在滚转、俯仰姿态控制迁移范围"


def check_native_range(name, value, fields):
    if not math.isfinite(value):
        return "非有限值"
    if name not in fields:
        return "固定版本元数据没有同名参数"
    native_range = fields[name].get("Range")
    if not native_range:
        return "固定版本没有声明可核查的数值范围"
    low, high = map(float, native_range.split())
    # AC_PID.cpp multiplies the derivative by _kd, so zero disables that term.
    # Zero also disables the error filter. These are native, logged settings.
    if name.endswith(("_RATE_FLTE", "_RATE_D")) and value == 0:
        return None
    epsilon = max(1, abs(low), abs(high)) * 1e-7
    return None if low - epsilon <= value <= high + epsilon else "超出固定版本的元数据范围"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tracking-root", required=True, type=Path)
    parser.add_argument("--window", nargs=2, type=float, action="append", required=True,
                        metavar=("START_BOOT_S", "END_BOOT_S"))
    args = parser.parse_args()
    tracking = args.tracking_root.resolve(strict=True)
    project = tracking.parent
    config = tracking / "configs"
    parsed = tracking / "data" / "flightlog_parsed"
    baseline = read_project_defaults(project / "config" / "autotune" / "baseline.param")
    commit = json.loads((project / "config" / "project.json").read_text(encoding="utf-8"))[
        "ardupilot"]["commit"]
    firmware = read_records(parsed / "flight_VER.csv")
    tag = re.compile(r"^ArduPlane V4\.7\.0 \(([0-9a-f]+)\)$")
    # Search text fields as the column labels are declared by the log.
    matches = [tag.fullmatch(value) for row in firmware for value in row.values()
               if isinstance(value, str)]
    if not any(m and len(m.group(1)) >= 8 and commit.startswith(m.group(1)) for m in matches):
        raise SystemExit("Structured VER does not match installed Plane-4.7.0")
    fields = firmware_metadata(config / "apm.pdef.xml")
    allowlist = allowed_controller_parameters()
    events = {}
    for row in read_records(parsed / "flight_PARM.csv"):
        events.setdefault(row["Name"].strip(), []).append((int(row["TimeUS"]), float(row["Value"])))
    windows = [tuple(round(t * 1e6) for t in pair) for pair in args.window]
    if any(end <= start for start, end in windows):
        raise SystemExit("Reference window end must follow its start")
    mapping, profile = [], {}
    for name in sorted(events.keys() | allowlist):
        entries = sorted(events.get(name, []), key=lambda entry: entry[0])
        active_entries = []
        changed_inside = False
        for start, end in windows:
            before = [entry for entry in entries if entry[0] <= start]
            current = before[-1] if before else (None, None)
            active_entries.append(current)
            changed_inside |= any(start < t <= end and v != current[1] for t, v in entries)
        active_values = [value for _, value in active_entries]
        value = active_values[0]
        reason = excluded_reason(name)
        status = "excluded"
        if name in allowlist:
            if any(v is None for v in active_values):
                reason = "参考时段开始前无该参数记录"
            elif changed_inside or len(set(active_values)) != 1:
                reason = "所选时段内或时段间参数不同"
            else:
                reason = check_native_range(name, value, fields)
                if reason is None:
                    profile[name] = value
                    status = "selected"
                    reason = "同固件与同名参数，写入 B，实际生效以回读为准"
                    if value == 0 and name.endswith(("_RATE_FLTE", "_RATE_D")):
                        reason = "固定版本 AC_PID 支持的零值禁用项，实际生效以回读为准"
        unit = fields.get(name, {}).get("Units", "")
        if not unit and name in allowlist:
            unit = "固件原生系数"
        mapping.append({
            "log_name": name, "reference_boot_s": ";".join(f"{s/1e6:g}–{e/1e6:g}" for s, e in windows),
            "effective_log_values": ";".join("" if v is None else f"{v:.10g}" for v in active_values),
            "last_event_time_us_at_windows": ";".join("" if t is None else str(t) for t, _ in active_entries),
            "firmware_unit": unit, "simulation_item": name if name in fields else "",
            "project_baseline_value": baseline.get(name, ""), "profile_status": status,
            "changed_inside_reference_window": changed_inside, "reason": reason,
        })
    if not profile:
        raise SystemExit("No verified controller parameters were selected")
    with (config / "flightlog_parameter_mapping.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(mapping[0]))
        writer.writeheader()
        writer.writerows(mapping)
    with (config / "flightlog_matched.param").open("w", encoding="ascii", newline="\n") as stream:
        stream.write(f"# Partial Plane-4.7.0 {commit} controller profile; see flightlog_parameter_mapping.csv\n")
        for name, value in profile.items():
            stream.write(f"{name},{value:.10g}\n")
    print(f"Selected {len(profile)} compatible parameters from {len(windows)} reference windows")


if __name__ == "__main__":
    main()
