"""Analyze completed one-factor turn-replay runs without changing their artifacts."""

import argparse
import json
import re
import os
from pathlib import Path

import numpy as np
import pandas as pd

import compare_flight_replay as replay
from compare_flight_replay import fm, plt


RUN_FACTORS = (
    "initial_airspeed_mps", "initial_altitude_m", "initial_heading_deg",
    "bridge_airspeed_reference_mps", "trim_throttle_pct", "trim_pitch_deg",
    "actuator_fidelity", "sensor_fidelity", "random_seed", "gust_enabled",
    "aero_mode", "wind_ned_mps", "throttle_management",
)
PLANT_SIGNALS = (
    "true_roll_deg", "true_pitch_deg", "true_yaw_deg", "airspeed_mps", "altitude_m",
    "alpha_deg", "beta_deg", "roll_rate_deg_s", "pitch_rate_deg_s", "yaw_rate_deg_s",
    "aileron_left_deg", "aileron_right_deg", "elevator_deg", "rudder_deg", "throttle_pct",
    "aileron_left_pwm_us", "aileron_right_pwm_us", "elevator_pwm_us", "rudder_pwm_us",
    "throttle_pwm_us", "servo_saturated",
)
LOG_SIGNALS = {
    "ATT": ["DesRoll", "Roll", "DesPitch", "Pitch", "Yaw", "AEKF"],
    "PIDY": ["Tar", "Act", "Err", "P", "I", "D", "FF", "DFF", "Dmod", "SRate", "Flags"],
    "PIDR": ["Tar", "Act", "Err", "P", "I", "D", "FF", "DFF", "Dmod", "SRate", "Flags"],
    "CTUN": ["RdO", "ThO", "As", "E2T"],
    "RCIN": ["C1", "C2", "C3", "C4"],
    "RCOU": ["C1", "C2", "C3", "C4", "C5"],
}
CONTROL_KEYS = {
    "SCALING_SPEED", "AIRSPEED_CRUISE", "KFF_RDDRMIX", "YAW2SRV_DAMP", "YAW2SRV_INT",
    "YAW2SRV_RLL", "YAW2SRV_SLIP", "YAW2SRV_IMAX", "YAW_RATE_ENABLE", "RC4_TRIM",
    *(f"SERVO{n}_{suffix}" for n in range(1, 6) for suffix in ("MIN", "MAX", "TRIM", "REVERSED", "FUNCTION")),
}
FOCUS_CASES = ("B_speed", "B_speed_mix0", "B_speed_mix", "B_speed_damp")


def finite_value(value):
    return float(value) if pd.notna(value) and np.isfinite(value) else None


def range_metrics(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    return {
        "samples": len(values),
        "minimum": float(values.min()) if len(values) else None,
        "median": float(np.median(values)) if len(values) else None,
        "maximum": float(values.max()) if len(values) else None,
        "abs_p95": float(np.quantile(abs(values), .95)) if len(values) else None,
    }


def log_window(path, columns, start, finish):
    kept = []
    for chunk in pd.read_csv(path, usecols=columns, chunksize=250_000):
        values = chunk.loc[chunk["TimeUS"].between(start, finish)]
        if len(values):
            kept.append(values)
    return pd.concat(kept, ignore_index=True) if kept else pd.DataFrame(columns=columns)


def normalize_rudder(pwm, params):
    minimum, maximum, trim, reversed_channel = (
        params[f"SERVO4_{name}"] for name in ("MIN", "MAX", "TRIM", "REVERSED")
    )
    if not minimum < trim < maximum or reversed_channel not in (0, 1) or params["SERVO4_FUNCTION"] != 21:
        raise ValueError("Inconsistent effective SERVO4 rudder mapping")
    displacement = pwm - trim
    denominator = np.where(displacement >= 0, maximum-trim, trim-minimum)
    return (-1 if reversed_channel else 1) * displacement / denominator


def observed_flight_controls(root, start, finish, event_time, output):
    parsed = root / "data" / "flightlog_parsed"
    configs = root / "configs"
    effective = pd.read_csv(configs / "flightlog_parameters_gentle_turn.csv").set_index("Name")
    names = {f"SERVO4_{suffix}" for suffix in ("MIN", "MAX", "TRIM", "REVERSED", "FUNCTION")}
    if not names.issubset(effective.index):
        raise ValueError("Incomplete logged SERVO4 controls for turn")
    change = pd.read_csv(configs / "flightlog_parameter_events.csv")
    if np.any(change["Name"].isin(names) & change["TimeUS"].between(start, finish, inclusive="right")):
        raise ValueError("Logged SERVO4 mapping changed inside the turn")
    if np.any(effective.loc[list(names), "TimeUS"] > start):
        raise ValueError("Logged SERVO4 snapshot extends past the turn start")
    parameters = effective.loc[list(names), "Value"]
    rcou = log_window(parsed / "flight_RCOU.csv", ["TimeUS", "C4"], start, finish)
    imu = log_window(parsed / "flight_IMU.csv", ["TimeUS", "I", "GyrZ", "GH"], start, finish)
    imu = imu.loc[imu["I"].eq(0) & imu["GH"].eq(1)].copy()
    replay.clock(rcou, "TimeUS")
    replay.clock(imu, "TimeUS")
    rcou["time_from_reversal_s"] = (rcou["TimeUS"]-event_time) / 1e6
    rcou["normalized_rudder_pwm_demand"] = normalize_rudder(rcou["C4"], parameters)
    imu["time_from_reversal_s"] = (imu["TimeUS"]-event_time) / 1e6
    imu["GyrZ_deg_s"] = np.rad2deg(imu["GyrZ"])
    rcou.to_csv(output / "flight_rudder_native.csv", index=False, encoding="utf-8-sig")
    imu.to_csv(output / "flight_gyro_z0_native.csv", index=False, encoding="utf-8-sig")
    return rcou, imu, {
        "rudder_source": "RCOU.C4 / same-window SERVO4 min, max, trim and reversal. PWM command fraction, not deflection.",
        "effective_rudder_parameters": {name: float(parameters[name]) for name in sorted(names)},
        "normalized_rudder_pwm_demand": range_metrics(rcou["normalized_rudder_pwm_demand"]),
        "gyro_source": "Healthy IMU instance 0 GyrZ, rad/s converted to deg/s. Sensor reading.",
        "gyro_z_deg_s": range_metrics(imu["GyrZ_deg_s"]),
    }


def read_run(root, label, run):
    record, manifest, start, finish, origin, model_start, profile, window = replay.replay_metadata(run)
    if not record.get("critical_parameter_readback_pass") or record["status"] != "complete":
        raise ValueError(f"Completed run with passing parameter readback required for {label}: {run}")
    config = replay.read_json(run / "config.json")
    source = replay.resolve_att(root, manifest["flight_att_csv"])
    flight = pd.read_csv(source, usecols=[*replay.ATT_COLUMNS, "Yaw"])
    flight = flight.loc[flight["TimeUS"].between(start, finish)].reset_index(drop=True)
    flight_s = replay.clock(flight, "TimeUS") / 1e6
    if max(np.diff(flight_s)) > 2 * replay.nominal_interval(flight_s) or not flight["AEKF"].eq(3).all():
        raise ValueError(f"Flight reference contains clock gaps or unexpected estimator in {source}")
    warmup = float(record["actual_warmup_s"])
    pairs, mapped = replay.pair_signals(run, flight, start, origin, model_start, warmup)
    replay.flight_auxiliaries(root, manifest, pairs)
    replay.append_errors(pairs)
    model_finish = model_start + (finish-start)/1e6
    plant = pd.read_csv(run / "trace.csv", usecols=[
        "model_time_s", "communication_error", "envelope_violation", *PLANT_SIGNALS,
    ])
    plant_t = replay.clock(plant, "model_time_s")
    case_rows = ((plant_t >= model_start) & (plant_t <= model_finish)
                 & plant["communication_error"].eq(0) & plant["envelope_violation"].eq(0))
    plant = plant.loc[case_rows].copy()
    plant["relative_s"] = plant["model_time_s"] - model_start
    logs = {}
    for key, channels in LOG_SIGNALS.items():
        path = run / f"internal_{key}.csv"
        if path.is_file():
            frame = pd.read_csv(path, usecols=["TimeUS", *channels])
            stamps = replay.clock(frame, "TimeUS") / 1e6
            model_times = stamps - mapped["step_s"]
            logs[key] = frame.loc[(model_times >= model_start) & (model_times <= model_finish)].copy()
            logs[key]["relative_s"] = model_times[logs[key].index] - model_start
    params = pd.read_csv(run / "parameter_validation.csv").set_index("Name", verify_integrity=True)
    cmd_signals = [
        name for name in mapped["cmd"]
        if "throttle" in name or name == "feedback_airspeed_mps"
    ]
    command = mapped["cmd"].loc[(mapped["grid"] >= model_start) & (mapped["grid"] <= model_finish)
                                & mapped["valid_packet"] & mapped["mode_valid"], cmd_signals].copy()
    command["relative_s"] = mapped["grid"][command.index] - model_start
    cmd_signals = [name for name in cmd_signals if pd.api.types.is_numeric_dtype(command[name])]
    native_target, native_target_summary = replay.native_target_evidence(mapped, model_start, model_finish)
    return {
        "label": label, "run": run, "profile": profile, "window": window,
        "configured_command": config["command"], "declared_experiment": config.get("turn_factor"),
        "signature": (start, finish, origin), "record": record, "pairs": pairs,
        "flight": flight, "plant": plant, "logs": logs, "params": params,
        "command": command, "command_signals": cmd_signals,
        "native_target": native_target, "native_target_summary": native_target_summary,
        "coverage": mapped["packet_info"], "model_analysis_start_s": model_start,
    }


def find_reversal(flight):
    target = flight["DesRoll"].to_numpy()
    changes = replay.angular_error(target[1:], target[:-1], "roll")
    crosses = target[:-1] * target[1:] < 0
    if not np.any(crosses):
        raise ValueError("Reference has no roll target reversal across zero")
    idx = int(np.argmax(np.where(crosses, abs(changes), -np.inf))) + 1
    return {
        "flight_TimeUS": int(flight["TimeUS"].iloc[idx]),
        "previous_roll_target_deg": float(target[idx-1]), "new_roll_target_deg": float(target[idx]),
        "step_deg": float(changes[idx-1]),
    }


def first_hit(time, predicate, start, end):
    indices = np.flatnonzero((time >= start) & (time < end) & predicate)
    return float(time[indices[0]] - start) if len(indices) else None


def reversal_metrics(label, signal, time, degrees, event_s, target, end_s):
    time = np.asarray(time)
    angle = np.asarray(degrees)
    valid = np.isfinite(angle)
    before = valid & (time < event_s)
    pre_event_deg = float(angle[np.flatnonzero(before)[-1]]) if before.any() else None
    sign = np.sign(target)
    crossed = pre_event_deg is not None and sign * pre_event_deg <= 0
    post = valid & (time >= event_s) & (time < end_s)
    metric = {
        "run": label, "source": signal, "pre_event_deg": pre_event_deg,
        "zero_crossing_s": first_hit(time, valid & (sign * angle >= 0), event_s, end_s) if crossed else None,
        "first_90pct_of_new_command_s": first_hit(time, valid & (sign * angle >= .9 * abs(target)),
                                                  event_s, end_s),
        "first_within_1deg_of_new_command_s": first_hit(time, valid & (abs(angle-target) <= 1),
                                                        event_s, end_s),
        **range_metrics(angle[post]),
    }
    if post.any():
        indices = np.flatnonzero(post)
        extreme = indices[int(np.argmax(sign * angle[indices]))]
        metric["directional_extreme_deg"] = float(angle[extreme])
        metric["directional_extreme_time_s"] = float(time[extreme] - event_s)
    else:
        metric["directional_extreme_deg"] = None
        metric["directional_extreme_time_s"] = None
    return metric


def plant_and_firmware_metrics(run, event_s):
    label = run["label"]
    rows = []
    for scope, bounds in {
        "full_window": (-np.inf, np.inf), "pre_reversal_1s": (event_s-1, event_s),
        "post_reversal_1s": (event_s, event_s+1), "post_reversal_3s": (event_s, event_s+3),
    }.items():
        for source, frame, channels in (
            ("model", run["plant"], PLANT_SIGNALS),
            ("command_adapter", run["command"], run["command_signals"]),
            *((kind, frame, LOG_SIGNALS[kind]) for kind, frame in run["logs"].items()),
        ):
            chosen = frame.loc[(frame["relative_s"] >= bounds[0]) & (frame["relative_s"] < bounds[1])]
            for channel in channels:
                metrics = range_metrics(chosen[channel])
                indicators = {}
                values = chosen[channel].dropna().to_numpy()
                if source == "PIDY" and channel == "Flags":
                    indicators["nonzero_samples"] = int(np.sum(values != 0))
                if source == "CTUN" and channel == "RdO":
                    indicators["ctun_abs_at_least_4500_samples"] = int(np.sum(abs(values) >= 4500))
                servo = {
                    "aileron_left_pwm_us": 1, "elevator_pwm_us": 2, "throttle_pwm_us": 3,
                    "rudder_pwm_us": 4, "aileron_right_pwm_us": 5,
                }.get(channel) if source == "model" else (
                    int(channel[1:]) if source == "RCOU" else None
                )
                if servo is not None:
                    params = run["params"]
                    low, high = (f"SERVO{servo}_MIN", f"SERVO{servo}_MAX")
                    if low in params.index and high in params.index:
                        minimum = params.at[low, "ReadBack"]
                        maximum = params.at[high, "ReadBack"]
                        if pd.notna(minimum) and pd.notna(maximum):
                            indicators["near_servo_min_samples"] = int(np.sum(values <= minimum+1))
                            indicators["near_servo_max_samples"] = int(np.sum(values >= maximum-1))
                            indicators["servo_min_us"] = minimum
                            indicators["servo_max_us"] = maximum
                if source == "model" and channel == "servo_saturated":
                    indicators["nonzero_samples"] = int(np.sum(values != 0))
                rows.append({"run": label, "scope": scope, "source": source, "signal": channel,
                             **metrics, **indicators})
    return rows


def legacy_yaw_chain(run):
    """Check the native legacy-yaw clamp and aileron mix on exact firmware timestamps."""
    required = {"PIDY", "CTUN", "RCIN", "RCOU"}
    params = run["params"]["ReadBack"]
    names = {
        "YAW_RATE_ENABLE", "KFF_RDDRMIX", "RC4_TRIM",
        *(f"SERVO{n}_{key}" for n in (1, 4, 5) for key in ("MIN","MAX","TRIM","REVERSED","FUNCTION")),
    }
    if not required.issubset(run["logs"]) or not names.issubset(params.index) or params.loc[list(names)].isna().any():
        return None, {"available": False, "reason": "Missing native data or effective interface parameters"}
    if params["YAW_RATE_ENABLE"] != 0 or (params["SERVO1_FUNCTION"],params["SERVO4_FUNCTION"],params["SERVO5_FUNCTION"]) != (4,21,4):
        return None, {"available": False, "reason": "Non-legacy yaw loop or different output function map"}
    logs = run["logs"]
    paired = logs["PIDY"][["TimeUS", "relative_s", "I", "D", "Flags"]].merge(
        logs["CTUN"][["TimeUS", "RdO"]], on="TimeUS", validate="one_to_one",
    ).merge(
        logs["RCIN"][["TimeUS", "C4"]].rename(columns={"C4": "RC4"}), on="TimeUS", validate="one_to_one",
    ).merge(logs["RCOU"][["TimeUS", "C1", "C4", "C5"]], on="TimeUS", validate="one_to_one")
    if paired.empty:
        return None, {"available": False, "reason": "Zero common native DataFlash timestamps"}

    def inverse_servo(n, pulses):
        minimum, middle, maximum = (params[f"SERVO{n}_{key}"] for key in ("MIN", "TRIM", "MAX"))
        affect = pulses - middle
        denominator = np.where(affect >= 0, maximum - middle, middle - minimum)
        direction = -1 if params[f"SERVO{n}_REVERSED"] else 1
        return direction * 4500 * affect / denominator

    ail_left = inverse_servo(1, paired["C1"])
    ail_right = inverse_servo(5, paired["C5"])
    before = 100 * (paired["I"] + paired["D"])
    first = np.clip(np.trunc(before), -4500, 4500)
    mixed = params["KFF_RDDRMIX"] * ail_left
    reconstructed = np.clip(np.trunc(first + mixed), -4500, 4500)
    valid = (paired["RC4"].eq(params["RC4_TRIM"]) & (abs(ail_left-ail_right) <= 15)
             & (abs(ail_left) < 4500) & (abs(ail_right) < 4500))
    paired["neutral_RC4_and_inverse_ail_valid"] = valid
    paired["aileron_from_pwm_cdeg"] = ail_left
    paired["aileron_right_minus_left_cdeg"] = ail_right - ail_left
    paired["legacy_unclamped_I_plus_D_cdeg"] = before
    paired["legacy_clamped_yaw_cdeg"] = first
    paired["inferred_mix_cdeg"] = replay.masked(mixed, valid)
    paired["reconstructed_RdO_cdeg"] = replay.masked(reconstructed, valid)
    paired["reconstructed_minus_logged_RdO_cdeg"] = replay.masked(reconstructed - paired["RdO"], valid)
    paired["legacy_preclamp_limit_exceeded"] = (abs(np.trunc(before)) > 4500)
    paired["logged_RdO_endpoint"] = abs(paired["RdO"]) >= 4500
    paired["logged_rudder_pwm_endpoint"] = (
        (paired["C4"] <= params["SERVO4_MIN"]+1) | (paired["C4"] >= params["SERVO4_MAX"]-1)
    )
    rail_times = paired.loc[paired["logged_rudder_pwm_endpoint"], "relative_s"].to_numpy()
    summary = {
        "available": True, "native_common_rows": len(paired), "reconstruction_valid_rows": int(valid.sum()),
        "legacy_before_clamp_cdeg": range_metrics(before),
        "legacy_preclamp_limit_exceeded_rows": int(paired["legacy_preclamp_limit_exceeded"].sum()),
        "logged_RdO_endpoint_rows": int(paired["logged_RdO_endpoint"].sum()),
        "logged_rudder_pwm_endpoint_rows": int(paired["logged_rudder_pwm_endpoint"].sum()),
        "first_rudder_endpoint_s_from_window_start": float(rail_times[0]) if len(rail_times) else None,
        "last_rudder_endpoint_s_from_window_start": float(rail_times[-1]) if len(rail_times) else None,
        "reconstructed_minus_logged_RdO_cdeg": replay.numeric_metrics(paired["reconstructed_minus_logged_RdO_cdeg"]),
    }
    return paired, summary


def paired_metrics(runs, shared, event_s):
    t = runs[0]["pairs"]["flight_relative_s"].to_numpy()
    scope_masks = {
        "full_window": shared, "pre_reversal_1s": shared & (t >= event_s-1) & (t < event_s),
        "post_reversal_1s": shared & (t >= event_s) & (t < event_s+1),
        "post_reversal_3s": shared & (t >= event_s) & (t < event_s+3),
    }
    rows = []
    for run in runs:
        for scope, mask in scope_masks.items():
            for row in replay.paired_metrics(run["pairs"], run["label"], run["window"], mask, scope):
                rows.append(row)
    return rows


def run_snapshot(run):
    params = run["params"]
    record = run["record"]
    return {
        "run": run["label"], "path": str(run["run"]), "profile": run["profile"],
        "declared_experiment": run["declared_experiment"],
        "model_analysis_start_s": run["model_analysis_start_s"],
        **run["coverage"],
        **{key: record.get(key) for key in RUN_FACTORS},
        "valid_original_ATT_rows": int((run["pairs"]["sim_att_valid"] & run["pairs"]["sim_truth_valid"]).sum()),
        "native_target_acceptance": run["native_target_summary"],
        "legacy_yaw_chain": run["yaw_chain_summary"],
        "selected_param_readback": {
            name: finite_value(params.at[name, "ReadBack"])
            for name in sorted(CONTROL_KEYS.intersection(params.index))
        },
    }


def contrast_snapshot(change, reference, factor):
    before = reference["params"]["ReadBack"]
    after = change["params"]["ReadBack"]
    first, second = before.align(after)
    equal = np.isclose(first, second, atol=1e-7, rtol=1e-6, equal_nan=True)
    return {
        "treatment": change["label"], "reference": reference["label"], "declared_factor": factor,
        "different_model_or_runtime_record_fields": [
            {"field": key, "reference": reference["record"].get(key), "treatment": change["record"].get(key)}
            for key in RUN_FACTORS if reference["record"].get(key) != change["record"].get(key)
        ],
        "different_parameter_readbacks": [
            {"name": key, "reference": finite_value(first[key]), "treatment": finite_value(second[key])}
            for key in first.index[~equal]
        ],
    }


def draw(runs, event, output):
    colors = plt.get_cmap("tab10").colors
    t0 = event["relative_s"]
    base = runs[0]["pairs"]
    flight_t = base["flight_relative_s"].to_numpy() - t0
    specs = [
        ("sim_target_roll_deg", "飞控目标滚转 (°)", "flight_target_roll_deg"),
        ("sim_estimate_roll_deg", "飞控估计滚转 (°)", "flight_estimate_roll_deg"),
        ("true_roll_deg", "模型真实滚转 (°)", None),
        ("sim_estimate_minus_flight_estimate_roll_deg", "仿真估计减实飞估计 (°)", None),
        ("airspeed_mps", "模型真空速 (m/s)", "flight_ctun_TAS_mps"),
        ("yaw_rate_deg_s", "模型体轴偏航角速度 (°/s)", None),
        ("beta_deg", "模型侧滑角 (°)", None),
        ("rudder_deg", "模型方向舵偏转 (°)", None),
    ]
    fig, axs = plt.subplots(4, 2, figsize=(14, 13), sharex=True, constrained_layout=True)
    for ax, (signal, ylabel, flight_column) in zip(axs.flat, specs):
        if flight_column and flight_column in base:
            replay.panel_series(ax, flight_t, base[flight_column], "实飞", "#252525", "--")
        for i, run in enumerate(runs):
            if signal in run["plant"]:
                frame = run["plant"]
                t = frame["relative_s"].to_numpy() - t0
            else:
                frame = run["pairs"]
                t = flight_t
            replay.panel_series(ax, t, frame[signal], run["label"], colors[i % len(colors)])
        ax.axvline(0, color="#777", linestyle=":", linewidth=.9)
        ax.set_xlim(-1, 3)
        ax.set_ylabel(ylabel)
        ax.grid(alpha=.22)
        ax.legend(loc="best", fontsize=8)
    for ax in axs[-1]:
        ax.set_xlabel("实飞滚转指令翻转后的时间 (s)")
    fig.suptitle("航点滚转反向回放 ｜ 同一实飞时钟")
    fig.savefig(output / "turn_factor_transient.png", dpi=165)
    plt.close(fig)

    channels = [
        ("model", "aileron_left_pwm_us", "左副翼输出 (μs)"),
        ("model", "rudder_pwm_us", "方向舵输出 (μs)"),
        ("model", "throttle_pct", "模型油门 (%)"),
        ("CTUN", "RdO", "固件 CTUN.RdO 原生值"),
        ("PIDY", "I", "固件 PIDY.I 原生值"),
        ("PIDY", "D", "固件 PIDY.D 原生值"),
        ("yaw_chain", "legacy_unclamped_I_plus_D_cdeg", "旧偏航环限幅前 I+D (cdeg)"),
        ("yaw_chain", "inferred_mix_cdeg", "副翼联动估算项 (cdeg)"),
    ]
    fig, axs = plt.subplots(4, 2, figsize=(14, 13), sharex=True, constrained_layout=True)
    for ax, (source, signal, ylabel) in zip(axs.flat, channels):
        for i, run in enumerate(runs):
            if source == "model":
                frame = run["plant"]
            elif source == "yaw_chain":
                frame = run["yaw_chain"]
            else:
                frame = run["logs"].get(source)
            if frame is not None and len(frame) >= 2:
                replay.panel_series(ax, frame["relative_s"].to_numpy()-t0, frame[signal],
                                     run["label"], colors[i % len(colors)])
        ax.axvline(0, color="#777", linestyle=":", linewidth=.9, label="_")
        if len(ax.lines) > 1:
            ax.legend(loc="best", fontsize=8)
        ax.set_xlim(-1, 3)
        ax.set_ylabel(ylabel)
        ax.grid(alpha=.22)
    for ax in axs[-1]:
        ax.set_xlabel("实飞滚转指令翻转后的时间 (s)")
    fig.suptitle("航点转弯回放 ｜ 舵机与偏航控制记录")
    fig.savefig(output / "turn_factor_control.png", dpi=165)
    plt.close(fig)


def draw_focus(runs, event, output, flight_controls):
    colors = plt.get_cmap("tab10").colors
    t0 = event["relative_s"]
    base = runs[0]["pairs"]
    t = base["flight_relative_s"].to_numpy() - t0
    fig, axs = plt.subplots(2, 2, figsize=(14, 8.5), sharex=True, constrained_layout=True)
    overlay, error, rudder, gyro = axs.flat
    replay.panel_series(overlay, t, base["flight_target_roll_deg"], "实飞目标", "#636363", ":")
    replay.panel_series(overlay, t, base["flight_estimate_roll_deg"], "实飞估计", "#1e1e1e", "--")
    if flight_controls:
        flight_rudder, flight_gyro, _ = flight_controls
        replay.panel_series(rudder, flight_rudder["time_from_reversal_s"], flight_rudder["normalized_rudder_pwm_demand"],
                            "实飞方向舵 PWM", "#1e1e1e", "--")
        replay.panel_series(gyro, flight_gyro["time_from_reversal_s"], flight_gyro["GyrZ_deg_s"],
                            "实飞 IMU0 陀螺", "#1e1e1e", "--")
    for i, run in enumerate(runs):
        pairs = run["pairs"]
        label = run["label"]
        color = colors[i % len(colors)]
        replay.panel_series(overlay, t, pairs["sim_estimate_roll_deg"], label, color)
        replay.panel_series(error, t, pairs["sim_estimate_minus_flight_estimate_roll_deg"], label, color)
        if "RCOU" in run["logs"]:
            frame = run["logs"]["RCOU"]
            pulses = normalize_rudder(frame["C4"], run["params"]["ReadBack"])
            replay.panel_series(rudder, frame["relative_s"].to_numpy()-t0, pulses, label, color)
        frame = run["plant"]
        replay.panel_series(gyro, frame["relative_s"].to_numpy()-t0, frame["yaw_rate_deg_s"], label, color)
    for ax, ylabel in zip(axs.flat, ("滚转目标与估计 (°)", "仿真估计减实飞估计 (°)",
                                   "方向舵 PWM 归一化指令", "体轴偏航角速度 (°/s)")):
        ax.axvline(0, color="#777", linestyle=":", linewidth=.9, label="_")
        ax.set_xlim(-.6, 3)
        ax.set_ylabel(ylabel)
        ax.grid(alpha=.22)
        if len(ax.lines) > 1:
            ax.legend(loc="best", fontsize=9)
    for ax in axs[-1]:
        ax.set_xlabel("实飞滚转指令翻转后的时间 (s)")
    fig.suptitle("航点反向转弯 ｜ 单项偏航参数对照")
    fig.savefig(output / "turn_factor_yaw_focus.png", dpi=165)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tracking-root", required=True, type=Path)
    parser.add_argument("--run", required=True, action="append", metavar="LABEL=RUN_DIRECTORY")
    parser.add_argument("--contrast", action="append", default=[], metavar="TREATMENT:REFERENCE:FACTOR")
    parser.add_argument("--flight-controls", action="store_true",
                        help="Include flight native RCOU.C4 and IMU0.GyrZ (unchanged parsed-log inputs)")
    parser.add_argument("--output", required=True, type=Path)
    opt = parser.parse_args()
    root = opt.tracking_root.resolve(strict=True)
    output = opt.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    cases = {}
    for specification in opt.run:
        label, provided = specification.split("=", 1)
        if not re.fullmatch(r"[\w.-]+", label) or label in cases:
            raise ValueError(f"Invalid or repeated case label {label}")
        path = Path(provided)
        run = path if path.is_absolute() else root / "results" / path
        cases[label] = read_run(root, label, run.resolve(strict=True))
    runs = list(cases.values())
    anchor = runs[0]
    flight = anchor["flight"]
    shared = np.ones(len(flight), dtype=bool)
    for run in runs:
        if run["signature"] != anchor["signature"] or not run["flight"].equals(flight):
            raise ValueError("All case runs must use the same replay ATT source and window")
        if run["configured_command"] != anchor["configured_command"]:
            raise ValueError(f"Configured command schedule differs in {run['label']}")
        pairs = run["pairs"]
        shared &= (pairs["sim_att_valid"] & pairs["sim_truth_valid"]).to_numpy()
    if not np.any(shared):
        raise ValueError("Cases have no common comparison timestamps")
    event = find_reversal(flight)
    start, finish, _ = anchor["signature"]
    event["relative_s"] = (event["flight_TimeUS"]-start)/1e6
    flight_controls = observed_flight_controls(root, start, finish, event["flight_TimeUS"], output) if opt.flight_controls else None
    t0 = event["relative_s"]
    end = min((finish-start)/1e6, t0+3)
    metrics = paired_metrics(runs, shared, t0)
    pd.DataFrame(metrics).to_csv(output / "turn_factor_metrics.csv", index=False, encoding="utf-8-sig")
    evidence, crossings = [], []
    ft = anchor["pairs"]["flight_relative_s"]
    for column in ("DesRoll", "Roll"):
        crossings.append(reversal_metrics("flight", column, ft, flight[column], t0,
                                          event["new_roll_target_deg"], end))
    pd.DataFrame({"flight_TimeUS": flight["TimeUS"], "flight_relative_s": ft,
                  "common_valid": shared}).to_csv(output / "turn_factor_common_times.csv",
                                                  index=False, encoding="utf-8-sig")
    for run in runs:
        pairs = run["pairs"].copy()
        pairs["common_valid"] = shared
        pairs.to_csv(output / f"{run['label']}_paired.csv", index=False, encoding="utf-8-sig")
        run["native_target"].to_csv(output / f"{run['label']}_target_native.csv", index=False, encoding="utf-8-sig")
        evidence.extend(plant_and_firmware_metrics(run, t0))
        run["yaw_chain"], run["yaw_chain_summary"] = legacy_yaw_chain(run)
        if run["yaw_chain"] is not None:
            run["yaw_chain"].to_csv(output / f"{run['label']}_yaw_chain_native.csv", index=False, encoding="utf-8-sig")
        for channel in ("DesRoll", "Roll"):
            att = run["logs"]["ATT"]
            crossings.append(reversal_metrics(run["label"], f"ATT.{channel}", att["relative_s"], att[channel],
                                              t0, event["new_roll_target_deg"], end))
        frame = run["plant"]
        crossings.append(reversal_metrics(run["label"], "model_true_roll", frame["relative_s"], frame["true_roll_deg"],
                                          t0, event["new_roll_target_deg"], end))
    pd.DataFrame(evidence).to_csv(output / "turn_factor_control_evidence.csv", index=False, encoding="utf-8-sig")
    pd.DataFrame(crossings).to_csv(output / "turn_factor_reversal.csv", index=False, encoding="utf-8-sig")
    contrasts = [item.split(":", 2) for item in opt.contrast]
    summary = {
        "native_flight_rows": len(flight), "common_paired_rows": int(shared.sum()), "reversal": event,
        "run_snapshots": [run_snapshot(run) for run in runs],
        "contrasts": [contrast_snapshot(cases[treatment], cases[reference], factor)
                      for treatment, reference, factor in contrasts],
        "observed_flight_controls": flight_controls[2] if flight_controls else None,
        "alignment": "Original native flight ATT timestamps, fixed origin and actual warmup; see compare_flight_replay.py.",
        "reversal_metrics": (
            "Largest native target sign reversal, 3 s post-event. First observed sample meeting a level, "
            "with no interpolation. Ninety percent and +/-1 degree use the post-switch target as a fixed marker "
            "even while logged targets evolve; these are neither settling time nor exact between-sample latency."
        ),
        "actuation": (
            "Servo endpoint observations use the effective SERVOx_MIN/MAX and a 1 us tolerance. "
            "The reconstructed legacy yaw path is clip4500(trunc(clip4500(trunc(100*(I+D)))+KFF_RDDRMIX*aileron)), "
            "using neutral RC4 and the non-railed inverse PWM aileron pair at exact shared DataFlash times. "
            "CTUN.RdO and PIDY columns retain firmware-native values; Flags nonzero counts are not decoded as saturation. "
            "Estimation, control effort, actuator deflection and model state do not prove causality independent of the contrasts."
        ),
    }
    (output / "turn_factor_comparison.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8"
    )
    font = Path(os.environ.get("WINDIR", "")) / "Fonts" / "msyh.ttc"
    if font.is_file():
        fm.fontManager.addfont(str(font))
        plt.rcParams["font.family"] = fm.FontProperties(fname=str(font)).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    draw(runs, event, output)
    focus = [cases[label] for label in FOCUS_CASES if label in cases]
    if len(focus) >= 2:
        draw_focus(focus, event, output, flight_controls)
    print(f"Compared {len(runs)} completed replays on {shared.sum()} common original ATT times.")


if __name__ == "__main__":
    main()
