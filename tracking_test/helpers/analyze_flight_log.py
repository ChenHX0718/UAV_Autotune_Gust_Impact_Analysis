#!/usr/bin/env python3
"""Analyze observed flight windows and reconstruct the time-effective logged parameters."""

import argparse
import json
import os
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


WINDOWS = (
    ("cruise", "巡航", 1470, 1510, "AUTO with near-constant roll demand, stable relative altitude and healthy airspeed"),
    ("gentle_turn", "平缓转弯", 1513, 1530, "AUTO waypoint transition at 1517.649 s; variable roll demand and stable relative altitude"),
)


def load_timed(directory, name, columns=None):
    usecols = None if columns is None else ["TimeUS", *columns]
    rows = pd.read_csv(directory / f"flight_{name}.csv", usecols=usecols)
    return rows.sort_values("TimeUS", kind="stable").reset_index(drop=True)


def plot_times(frame, values, factor=1):
    times = frame.TimeUS.to_numpy() / 1e6
    signal = frame[values].to_numpy(dtype=float) * factor
    dt = np.diff(times)
    dt = dt[dt > 0]
    if len(dt):
        cuts = np.flatnonzero(np.diff(times) > max(0.2, 5 * np.median(dt))) + 1
        return np.insert(times, cuts, np.nan), np.insert(signal, cuts, np.nan)
    return times, signal


def show_series(ax, frame, column, label, factor=1, **line):
    time, values = plot_times(frame, column, factor)
    ax.plot(time, values, label=label, **line)


def stats(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if not len(values):
        return {"minimum": None, "median": None, "maximum": None}
    return {"minimum": float(values.min()), "median": float(np.median(values)), "maximum": float(values.max())}


def summarize_flight(windows, data, folder, servo_columns, snapshot):
    slices = {n: f[f.TimeUS.between(windows[2] * 1e6, windows[3] * 1e6)].copy() for n, f in data.items()}
    name, title, start_s, end_s, reason = windows
    att = slices["ATT"]
    health = slices["ARSP"]
    mode = data["MODE"]
    before = mode[mode.TimeUS <= start_s * 1e6]
    if before.empty or before.iloc[-1].ModeNum != 10 or any(mode.TimeUS.between(start_s * 1e6, end_s * 1e6)):
        raise ValueError(f"{name} must stay in AUTO for the whole window")
    if att.empty or health.empty or not (health.H.eq(1) & health.U.eq(1)).all():
        raise ValueError(f"Missing valid ATT or primary indicated airspeed in {name}")
    dt = np.diff(att.TimeUS.to_numpy()) / 1e6
    if np.any(dt <= 0) or dt.max() > 0.2:
        raise ValueError(f"Invalid ATT clock or gap over 0.2 s in {name}")
    metrics = {
        "window": name, "time_basis": "DataFlash TimeUS since boot", "start_s": start_s, "end_s": end_s,
        "mode_num": 10, "mode": "AUTO", "selection_reason": reason, "att_samples": int(len(att)),
        "att_median_hz": float(1 / np.median(dt)), "att_max_gap_s": float(max(dt)),
        "primary_indicated_airspeed_mps": stats(health.Airspeed), "relative_home_alt_m": stats(slices["POS"].RelHomeAlt),
        "controller_throttle_pct": stats(slices["CTUN"].ThO),
    }
    metrics["sample_rate_hz_from_median_delta"] = {}
    for message_type, frame in slices.items():
        deltas = np.diff(frame.TimeUS.to_numpy()) / 1e6
        deltas = deltas[deltas > 0]
        if len(deltas):
            metrics["sample_rate_hz_from_median_delta"][message_type] = float(1 / np.median(deltas))
    metrics["pwm_limits"] = []
    for column, label in servo_columns:
        channel = column.removeprefix("C")
        lower = float(snapshot.loc[f"SERVO{channel}_MIN", "Value"])
        upper = float(snapshot.loc[f"SERVO{channel}_MAX", "Value"])
        signal = slices["RCOU"][column]
        metrics["pwm_limits"].append({
            "channel": column, "servo_function": label, "configured_min_us": lower,
            "configured_max_us": upper, "measured": stats(signal),
            "endpoint_samples": int(((signal <= lower) | (signal >= upper)).sum()),
        })
    err = att[["TimeUS"]].copy()
    for axis in ("Roll", "Pitch"):
        err[f"{axis}Error"] = att[f"Des{axis}"] - att[axis]
        values = err[f"{axis}Error"].to_numpy()
        metrics[axis.lower()] = {
            "target_deg": stats(att[f"Des{axis}"]), "estimate_deg": stats(att[axis]),
            "rmse_deg": float(np.sqrt(np.mean(values ** 2))), "maximum_absolute_error_deg": float(max(abs(values))),
            "mean_error_deg": float(np.mean(values)),
        }
    merged = att.merge(err, on="TimeUS", validate="one_to_one")
    merged.insert(1, "BootTime_s", merged.TimeUS / 1e6)
    merged.to_csv(folder / f"flight_{name}_tracking.csv", index=False, encoding="utf-8-sig")

    fig, axs = plt.subplots(3, 1, figsize=(12, 9), sharex=True, constrained_layout=True)
    fig.suptitle(f"实飞 {title} | AUTO 模式姿态目标与估计")
    for ax, axis, label in zip(axs[:2], ("Roll", "Pitch"), ("滚转", "俯仰")):
        show_series(ax, att, f"Des{axis}", "飞控内部目标", linestyle="--", color="#a9441d")
        show_series(ax, att, axis, "飞控姿态估计", color="#12607a")
        ax.set_ylabel(f"{label}角 (°)")
    show_series(axs[2], err, "RollError", "滚转误差")
    show_series(axs[2], err, "PitchError", "俯仰误差")
    axs[2].set_ylabel("目标减估计 (°)")
    axs[2].set_xlabel("飞控启动后时间 (s)")
    for ax in axs:
        ax.grid(alpha=.28)
        ax.set_xlim(start_s, end_s)
        ax.legend(loc="best")
    fig.savefig(folder / f"flight_{name}_attitude.png", dpi=170)
    plt.close(fig)

    fig, axs = plt.subplots(5, 1, figsize=(12, 12), sharex=True, constrained_layout=True)
    fig.suptitle(f"实飞 {title} | 空速、高度、油门、陀螺与舵机输出")
    show_series(axs[0], health, "Airspeed", "健康主空速传感器")
    axs[0].set_ylabel("指示空速 (m/s)")
    show_series(axs[1], slices["POS"], "RelHomeAlt", "相对 Home 高度")
    axs[1].set_ylabel("相对高度 (m)")
    show_series(axs[2], slices["CTUN"], "ThO", "飞控油门输出")
    axs[2].set_ylabel("油门 (%)")
    for column, label in zip(("GyrX", "GyrY", "GyrZ"), ("p", "q", "r")):
        show_series(axs[3], slices["IMU"], column, label, factor=180 / np.pi)
    axs[3].set_ylabel("角速度 (°/s)")
    for column, label in servo_columns:
        if column in slices["RCOU"]:
            show_series(axs[4], slices["RCOU"], column, f"{label} {column}")
    axs[4].set_ylabel("输出 PWM (μs)")
    axs[4].set_xlabel("飞控启动后时间 (s)")
    for ax in axs:
        ax.grid(alpha=.28)
        ax.set_xlim(start_s, end_s)
        if ax.lines:
            ax.legend(loc="best")
    fig.savefig(folder / f"flight_{name}_auxiliary.png", dpi=170)
    plt.close(fig)
    return metrics


def checkpoint(params, stamp):
    return params[params.TimeUS <= stamp * 1e6].drop_duplicates("Name", keep="last").set_index("Name")


def snapshot_parameters(params, config):
    snapshots = {name: checkpoint(params, start) for name, _, start, _, _ in WINDOWS}
    changes = []
    for name, history in params.groupby("Name"):
        previous = history.Value.shift()
        for row in history[history.Value.ne(previous)].itertuples():
            changes.append({"TimeUS": row.TimeUS, "Name": name, "Value": row.Value, "Default": row.Default,
                            "ByteOffset": row.ByteOffset, "Kind": "first_record" if row.Index == history.index[0] else "change"})
    pd.DataFrame(changes).sort_values(["TimeUS", "ByteOffset"]).to_csv(config / "flightlog_parameter_events.csv", index=False)
    for key, snapshot in snapshots.items():
        snapshot.sort_index().reset_index().to_csv(config / f"flightlog_parameters_{key}.csv", index=False)

    return snapshots, pd.DataFrame(changes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parsed", type=Path, required=True)
    parser.add_argument("--project", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--configs", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    args.configs.mkdir(parents=True, exist_ok=True)
    font_path = Path(os.environ.get("WINDIR", "")) / "Fonts" / "msyh.ttc"
    if font_path.is_file():
        fm.fontManager.addfont(str(font_path))
        plt.rcParams["font.family"] = fm.FontProperties(fname=str(font_path)).get_name()
    plt.rcParams["axes.unicode_minus"] = False

    schema = json.loads((args.parsed / "dataflash_summary.json").read_text(encoding="utf-8"))
    expected = json.loads((args.project / "config/project.json").read_text(encoding="utf-8-sig"))["ardupilot"]["commit"]
    versions = load_timed(args.parsed, "VER")
    fw_matches = len(versions) > 0 and versions.FWS.str.contains(expected[:8], regex=False).all()
    if not fw_matches:
        raise ValueError("VER firmware revision does not match the project's recorded revision prefix")
    params = load_timed(args.parsed, "PARM")
    snapshots, changes = snapshot_parameters(params, args.configs)
    snapshot = snapshots["cruise"]
    servo_labels = {4: "副翼", 19: "升降舵", 70: "油门", 77: "左油门", 78: "右油门"}
    servo_columns = []
    for name, row in snapshot.iterrows():
        if name.startswith("SERVO") and name.endswith("_FUNCTION") and int(row.Value) in servo_labels:
            channel = int(name.removeprefix("SERVO").removesuffix("_FUNCTION"))
            servo_columns.append((f"C{channel}", servo_labels[int(row.Value)]))
    primary_id = int(snapshot.loc["ARSPD_PRIMARY", "Value"])
    data = {
        "ATT": load_timed(args.parsed, "ATT"), "ARSP": load_timed(args.parsed, "ARSP").query("I == @primary_id"),
        "POS": load_timed(args.parsed, "POS", ["RelHomeAlt"]), "CTUN": load_timed(args.parsed, "CTUN", ["ThO"]),
        "IMU": load_timed(args.parsed, "IMU", ["I", "GyrX", "GyrY", "GyrZ"]).query("I == 0"),
        "RCOU": load_timed(args.parsed, "RCOU"), "MODE": load_timed(args.parsed, "MODE"),
    }
    windows = [summarize_flight(window, data, args.output, servo_columns, snapshots[window[0]]) for window in WINDOWS]
    pd.DataFrame([{
        "Window": w["window"], "Start_s": w["start_s"], "End_s": w["end_s"], "Mode": w["mode"],
        "AirspeedMedian_mps": w["primary_indicated_airspeed_mps"]["median"], "Reason": w["selection_reason"]
    } for w in windows]).to_csv(args.output / "flight_windows.csv", index=False)
    messages = load_timed(args.parsed, "MSG")
    msgs = messages.Message.str.contains("[Aa]rmed|[Dd]isarmed|[Ll]and|[Tt]akeoff|[Ff]ailsafe|[Ww]aypoint #1 dist 4m", regex=True, na=False)
    messages.loc[msgs, ["TimeUS", "Message"]].to_csv(args.output / "flight_event_messages.csv", index=False)
    stamp = data["ATT"].TimeUS
    unusual_gaps = stamp.diff() > 200_000
    gap_table = pd.DataFrame({"PreviousTimeUS": stamp.shift()[unusual_gaps].astype("int64"),
                              "FollowingTimeUS": stamp[unusual_gaps],
                              "Gap_s": stamp.diff()[unusual_gaps] / 1e6})
    gap_table.to_csv(args.output / "flight_attitude_gaps.csv", index=False)
    result = {
        "firmware": versions.to_dict(orient="records"), "project_firmware_commit": expected,
        "match_evidence": "VER contains the project's eight-character commit prefix and product version; flight board uses ChibiOS",
        "logged_mode_intervals_start": data["MODE"].to_dict(orient="records"),
        "logged_arming_events": load_timed(args.parsed, "ARM").to_dict(orient="records"),
        "attitude_log_start_s": int(stamp.iloc[0]) / 1e6, "attitude_log_end_s": int(stamp.iloc[-1]) / 1e6,
        "attitude_gaps_over_point_two_s": gap_table.to_dict(orient="records"),
        "parameter_event_count": len(changes), "parameter_change_count": int(changes.Kind.eq("change").sum()),
        "primary_airspeed_instance": primary_id, "servo_output_columns": servo_columns,
        "att_field_units": schema["formats"]["ATT"]["units"], "arsp_field_units": schema["formats"]["ARSP"]["units"],
        "imu_field_units": schema["formats"]["IMU"]["units"], "rcou_field_units": schema["formats"]["RCOU"]["units"],
        "limits": "Flight ATT response is an estimator output. AUTO outer loops and wind were active in flight. Neither segment identifies full closed-loop dynamics.",
        "windows": windows,
    }
    (args.output / "flight_comparison.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(result, ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()


