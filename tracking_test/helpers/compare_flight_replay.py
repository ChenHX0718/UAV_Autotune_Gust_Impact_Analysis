"""Compare flight replay at the recorded flight ATT sample times.

Read completed tracking run artifacts. Use the configured flight origin and
the measured closed-loop warmup clock; never estimate an alignment lag.
"""

import argparse
import json
import re
import os
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


AXES = ("roll", "pitch")
ATT_COLUMNS = ["TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch", "AEKF"]
PROFILES = {"project_original": "A 工程参数", "flightlog_matched": "B 实飞参数"}
UPDATE_TOLERANCE_S = 0.001
TARGET_TOLERANCE_DEG = 0.2
REQUEST_TOLERANCE_DEG = 0.02
MAX_FIRMWARE_HOLD_INTERVALS = 2


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def read_csv(path, columns=None):
    return pd.read_csv(path, usecols=columns)


def clock(frame, key):
    stamps = frame[key].to_numpy(dtype=float)
    if len(stamps) < 2 or not np.all(np.isfinite(stamps)) or not np.all(np.diff(stamps) > 0):
        raise ValueError(f"Expected at least two finite strictly increasing timestamps in {key}")
    return stamps


def nominal_interval(stamps):
    return float(np.median(np.diff(stamps)))


def prior_sample(times, query, max_age, *, allow_tail=False):
    """Use the most recent native sample subject to causal age and gap limits."""
    raw = np.searchsorted(times, query + 1e-10, side="right") - 1
    i = np.maximum(raw, 0)
    age = query - times[i]
    valid = (raw >= 0) & (age <= max_age + 1e-10)
    if not allow_tail:
        valid &= query <= times[-1] + 1e-10
    next_i = np.minimum(i + 1, len(times) - 1)
    # A missing interval is retained as unavailable, even within the age
    # bound, except at an exact observed sample.
    valid &= ((times[next_i] - times[i] <= max_age + 1e-10) | (age <= 1e-10))
    return i, valid


def selected(values, indices, valid):
    return np.where(valid, np.asarray(values, dtype=float)[indices], np.nan)


def masked(values, valid):
    return np.where(valid, np.asarray(values, dtype=float), np.nan)


def clock_join(reference, observed):
    index = pd.Index(np.round(observed, 9)).get_indexer(np.round(reference, 9))
    return np.maximum(index, 0), index >= 0


def angular_error(left, right, axis):
    difference = np.asarray(left, dtype=float) - np.asarray(right, dtype=float)
    if axis == "roll":
        difference = (difference + 180) % 360 - 180
    return difference


def numeric_metrics(values):
    finite = np.asarray(values, dtype=float)
    finite = finite[np.isfinite(finite)]
    if not len(finite):
        return {"samples": 0, "rmse": None, "mean": None, "median_abs": None,
                "p95_abs": None, "max_abs": None}
    return {
        "samples": len(finite), "rmse": float(np.sqrt(np.mean(finite**2))),
        "mean": float(np.mean(finite)), "median_abs": float(np.median(abs(finite))),
        "p95_abs": float(np.quantile(abs(finite), 0.95)), "max_abs": float(np.max(abs(finite))),
    }


def resolve_att(root, path):
    source = Path(path)
    return source if source.is_absolute() else root / source


def flight_auxiliaries(root, manifest, pairs):
    sources = {
        "ctun": ("flight_ctun_csv", ["As", "E2T", "ThO"]),
        "pos": ("flight_pos_csv", ["Alt", "RelHomeAlt"]),
        "arsp": ("flight_arsp_csv", ["Airspeed"]),
    }
    query = pairs["flight_TimeUS"].to_numpy(dtype=float) / 1e6
    for name, (key, channels) in sources.items():
        if key not in manifest:
            continue
        frame = read_csv(resolve_att(root, manifest[key]), ["TimeUS", *channels])
        native = clock(frame, "TimeUS") / 1e6
        index, valid = prior_sample(native, query, 2 * nominal_interval(native))
        pairs[f"flight_{name}_TimeUS"] = selected(frame["TimeUS"], index, valid)
        pairs[f"flight_{name}_age_s"] = masked(query - native[index], valid)
        for channel in channels:
            pairs[f"flight_{name}_{channel}"] = selected(frame[channel], index, valid)
    if "flight_ctun_As" in pairs:
        pairs["flight_ctun_TAS_mps"] = pairs["flight_ctun_As"] * pairs["flight_ctun_E2T"]


def replay_metadata(run):
    record = read_json(run / "run_record.json")
    config = read_json(run / "config.json")
    path = run / "replay_manifest.json"
    manifest = read_json(path) if path.is_file() else config["replay"]
    start = int(manifest["flight_start_time_us"])
    finish = int(manifest["flight_end_time_us"])
    preroll = float(manifest["preroll_s"])
    origin = int(manifest.get("flight_replay_origin_time_us", start - round(preroll * 1e6)))
    model_start = float(manifest.get("model_analysis_start_s", float(record["actual_warmup_s"]) + preroll))
    warmup = float(record["actual_warmup_s"])
    if finish <= start or preroll < 0 or origin != start - round(preroll * 1e6):
        raise ValueError(f"Inconsistent flight window or preroll in {run}")
    if not np.isclose(model_start, warmup + preroll, rtol=0.0, atol=1e-8):
        raise ValueError(f"Comparison start must be final warmup plus exact preroll in {run}")
    profile = manifest.get("profile", record["profile"])
    if profile != record["profile"]:
        raise ValueError(f"Manifest profile differs from run record in {run}")
    label = manifest.get("output_label", f"{start/1e6:g}-{finish/1e6:g}")
    label = re.sub(r"[^\w-]+", "_", str(label), flags=re.UNICODE)
    return record, manifest, start, finish, origin, model_start, profile, label


def communication_evidence(run, grid, json_grid, step):
    packet = read_csv(run / "packet_trace.csv")
    packet_time = clock(packet, "sim_time_s")
    i, known = clock_join(grid, packet_time)
    frames = packet["frame_count"].to_numpy()
    dropped = packet["dropped_packets"].to_numpy()
    invalid = packet["invalid_packets"].to_numpy()
    lost = np.r_[False, (np.diff(frames) != 1) | (np.diff(dropped) > 0) | (np.diff(invalid) > 0)]
    valid = (
        known & ~lost[i] & np.isclose(packet["frame_rate_hz"].to_numpy()[i], 1 / step, atol=0.1)
        & np.isclose(packet["packet_timestamp_s"].to_numpy()[i], json_grid, rtol=0.0, atol=1e-6)
    )
    return valid, frames[i], {
        "packet_dropped": int(max(dropped)),
        "packet_invalid": int(max(invalid)),
        "packet_duplicate": int(packet["duplicate_packets"].max()),
    }


def pair_signals(run, flight, start, origin, model_start, model_warmup, clock_mapper=None):
    cmd = read_csv(run / "tracking_command_trace.csv")
    grid = clock(cmd, "model_time_s")
    json_grid = clock(cmd, "json_time_s")
    step = nominal_interval(grid)
    if not np.all(np.isclose(json_grid - grid, step, atol=1e-6, rtol=0)):
        raise ValueError(f"JSON clock convention differs from the native model grid in {run}")

    valid_packet, grid_frame, packet_info = communication_evidence(run, grid, json_grid, step)
    sim_att = read_csv(run / "internal_ATT.csv", ATT_COLUMNS)
    sim_att_time = clock(sim_att, "TimeUS") / 1e6
    if clock_mapper is not None:
        sim_att_time = clock_mapper(sim_att_time)
    sim_att_dt = nominal_interval(sim_att_time)
    model_trace = read_csv(run / "trace.csv", [
        "model_time_s", "true_roll_deg", "true_pitch_deg", "airspeed_mps", "altitude_m",
        "airspeed_out_of_range", "alpha_out_of_range", "envelope_violation", "servo_saturated",
    ])
    native_trace_time = clock(model_trace, "model_time_s")
    plant_grid_idx, plant_grid_valid = clock_join(grid, native_trace_time)
    envelope_valid = plant_grid_valid.copy()
    for flag in ("airspeed_out_of_range", "alpha_out_of_range", "envelope_violation"):
        envelope_valid &= model_trace[flag].to_numpy(dtype=float)[plant_grid_idx] == 0
    mode_valid = cmd["mode_number"].eq(5).to_numpy() & cmd["armed"].eq(1).to_numpy()
    # Restrict the existing AP scheduler rounding allowance to assigning a
    # firmware observation to a native command tick. The standard runner
    # holds a final sample no longer than two ATT periods.
    att_grid_idx, att_grid_valid = prior_sample(
        sim_att_time, json_grid + UPDATE_TOLERANCE_S,
        MAX_FIRMWARE_HOLD_INTERVALS * sim_att_dt + UPDATE_TOLERANCE_S, allow_tail=True,
    )
    att_grid_valid &= valid_packet & mode_valid & envelope_valid

    relative = (flight["TimeUS"].to_numpy(dtype=np.int64) - start) / 1e6
    elapsed = (flight["TimeUS"].to_numpy(dtype=np.int64) - origin) / 1e6
    request_model_time = model_start + relative
    cmd_idx, request_valid = prior_sample(grid, request_model_time, step * 1.1)
    request_valid &= mode_valid[cmd_idx] & (request_model_time >= model_warmup)
    packet_valid = request_valid & valid_packet[cmd_idx]
    target_valid = packet_valid & att_grid_valid[cmd_idx]
    att_idx = att_grid_idx[cmd_idx]
    plant_idx = plant_grid_idx[cmd_idx]
    truth_valid = packet_valid & envelope_valid[cmd_idx]
    pairs = pd.DataFrame({
        "flight_TimeUS": flight["TimeUS"].to_numpy(dtype=np.int64),
        "flight_relative_s": relative, "replay_elapsed_s": elapsed,
        "requested_model_time_s": request_model_time,
        "flight_ekf": flight["AEKF"].to_numpy(),
        "cmd_model_time_s": selected(grid, cmd_idx, request_valid),
        "cmd_json_time_s": selected(json_grid, cmd_idx, request_valid),
        "cmd_age_s": masked(request_model_time-grid[cmd_idx], request_valid),
        "sim_ATT_TimeUS": selected(sim_att["TimeUS"], att_idx, target_valid),
        "sim_ATT_json_time_s": selected(sim_att_time, att_idx, target_valid),
        "sim_ATT_age_s": masked(request_model_time + step - sim_att_time[att_idx], target_valid),
        "plant_model_time_s": selected(native_trace_time, plant_idx, truth_valid),
        "sim_ekf": selected(sim_att["AEKF"], att_idx, target_valid),
        "packet_frame_count": selected(grid_frame, cmd_idx, packet_valid),
        "cmd_valid": request_valid, "packet_valid": packet_valid,
        "sim_att_valid": target_valid, "sim_truth_valid": truth_valid,
    })
    for axis in AXES:
        field = axis.capitalize()
        pairs[f"flight_target_{axis}_deg"] = flight[f"Des{field}"].to_numpy()
        pairs[f"flight_estimate_{axis}_deg"] = flight[field].to_numpy()
        pairs[f"sim_request_{axis}_deg"] = selected(cmd[f"request_{axis}_deg"], cmd_idx, request_valid)
        pairs[f"sim_rc_{axis}_us"] = selected(cmd[f"{axis}_rc_us"], cmd_idx, packet_valid)
        pairs[f"sim_target_{axis}_deg"] = selected(sim_att[f"Des{field}"], att_idx, target_valid)
        pairs[f"sim_estimate_{axis}_deg"] = selected(sim_att[field], att_idx, target_valid)
        pairs[f"sim_truth_{axis}_deg"] = selected(model_trace[f"true_{axis}_deg"], plant_idx, truth_valid)
    for channel in ("airspeed_mps", "altitude_m", "servo_saturated"):
        pairs[f"sim_{channel}"] = selected(model_trace[channel], plant_idx, truth_valid)

    mapped = {
        "grid": grid, "json_grid": json_grid, "cmd": cmd, "step_s": step,
        "sim_att": sim_att, "sim_att_time": sim_att_time, "att_interval_s": sim_att_dt,
        "clock_mapper": clock_mapper,
        "valid_packet": valid_packet, "mode_valid": mode_valid, "packet_info": packet_info,
    }
    return pairs, mapped


COMPARISONS = {
    "flight_target_minus_flight_estimate": ("flight_target", "flight_estimate"),
    "flight_target_minus_sim_request": ("flight_target", "sim_request"),
    "flight_target_minus_sim_target": ("flight_target", "sim_target"),
    "sim_request_minus_sim_target": ("sim_request", "sim_target"),
    "sim_target_minus_sim_estimate": ("sim_target", "sim_estimate"),
    "sim_estimate_minus_flight_estimate": ("sim_estimate", "flight_estimate"),
    "sim_target_minus_sim_truth": ("sim_target", "sim_truth"),
    "sim_estimate_minus_sim_truth": ("sim_estimate", "sim_truth"),
    "sim_truth_minus_flight_estimate": ("sim_truth", "flight_estimate"),
}


def append_errors(pairs):
    for axis in AXES:
        for name, (first, second) in COMPARISONS.items():
            pairs[f"{name}_{axis}_deg"] = angular_error(
                pairs[f"{first}_{axis}_deg"], pairs[f"{second}_{axis}_deg"], axis,
            )


def paired_metrics(pairs, profile, window, mask, scope):
    rows = []
    for axis in AXES:
        for comparison in COMPARISONS:
            error = pairs.loc[mask, f"{comparison}_{axis}_deg"]
            metrics = numeric_metrics(error)
            fraction = float((abs(error.dropna()) > TARGET_TOLERANCE_DEG).mean()) if metrics["samples"] else None
            rows.append({
                "window": window, "profile": profile, "scope": scope, "axis": axis,
                "comparison": comparison, "reference_rows": int(np.sum(mask)),
                "fraction_abs_gt_0_2_deg": fraction, **metrics,
            })
    return rows


def ekf_counts(values):
    return {str(int(k)): int(v) for k, v in values.dropna().value_counts().sort_index().items()}


def native_rc_evidence(run, mapped, model_start, model_finish):
    path = run / "internal_RCIN.csv"
    if not path.is_file():
        return pd.DataFrame(), {"available": False}
    rcin = read_csv(path, ["TimeUS", "C1", "C2"])
    native_all = clock(rcin, "TimeUS") / 1e6
    if mapped.get("clock_mapper") is not None:
        native_all = mapped["clock_mapper"](native_all)
    command_start = model_start + mapped["step_s"]
    command_end = model_finish + mapped["step_s"]
    cut = (native_all >= command_start) & (native_all <= command_end)
    native = native_all[cut]
    source = rcin.loc[cut].reset_index(drop=True)
    grid = mapped["json_grid"]
    idx, valid = prior_sample(grid, native + UPDATE_TOLERANCE_S, mapped["step_s"] * 1.1)
    valid &= mapped["mode_valid"][idx] & mapped["valid_packet"][idx]
    observed = {
        "firmware_RCIN_TimeUS": source["TimeUS"], "replay_RCin_time_s": native - command_start,
        "sim_command_model_time_s": selected(mapped["grid"], idx, valid),
        "sim_command_json_time_s": selected(grid, idx, valid),
        "command_age_s": masked(native - grid[idx], valid),
    }
    summary = {"available": True, "native_rows": len(source)}
    for axis, channel in zip(AXES, ("C1", "C2")):
        sent = selected(mapped["cmd"][f"{axis}_rc_us"], idx, valid)
        actual = source[channel].to_numpy(dtype=float)
        delta = actual - sent
        observed[f"sent_{axis}_us"] = sent
        observed[f"recorded_{axis}_us"] = actual
        observed[f"recorded_minus_sent_{axis}_us"] = delta
        m = numeric_metrics(delta)
        finite = np.isfinite(delta)
        m["exact_match"] = int(np.sum(finite & (delta == 0)))
        m["within_1_us"] = int(np.sum(finite & (abs(delta) <= 1)))
        summary[axis] = m
    return pd.DataFrame(observed), summary


def native_target_evidence(mapped, model_start, model_finish):
    att_time = mapped["sim_att_time"]
    grid = mapped["json_grid"]
    h = mapped["step_s"]
    selected_rows = (att_time >= model_start + h) & (att_time <= model_finish + h)
    native = att_time[selected_rows]
    att = mapped["sim_att"].loc[selected_rows].reset_index(drop=True)
    i, valid = prior_sample(grid, native + UPDATE_TOLERANCE_S, h * 1.1)
    valid &= mapped["mode_valid"][i] & mapped["valid_packet"][i]
    observed = {
        "firmware_ATT_TimeUS": att["TimeUS"],
        "relative_time_s": native - (model_start + h),
        "sim_command_model_time_s": selected(mapped["grid"], i, valid),
        "sim_command_json_time_s": selected(grid, i, valid),
        "command_age_s": masked(native - grid[i], valid),
    }
    met = {"native_rows": len(att), "matched_clock_rows": int(valid.sum())}
    for axis in AXES:
        request_grid = mapped["cmd"][f"request_{axis}_deg"].to_numpy(dtype=float)
        request = selected(request_grid, i, valid)
        target = att[f"Des{axis.capitalize()}"].to_numpy(dtype=float)
        delta = angular_error(request, target, axis)
        significant_update = np.r_[True, abs(angular_error(request_grid[1:], request_grid[:-1], axis))
                                   > TARGET_TOLERANCE_DEG]
        last_update = np.maximum.accumulate(np.where(significant_update, grid, -np.inf))
        recent_update = (native - last_update[i]) <= mapped["att_interval_s"] + h
        observed[f"sim_request_{axis}_deg"] = request
        observed[f"sim_target_{axis}_deg"] = target
        observed[f"request_minus_target_{axis}_deg"] = delta
        observed[f"recent_large_request_update_{axis}"] = valid & recent_update
        met[axis] = {
            "all_errors_deg": numeric_metrics(delta),
            "outside_recent_large_update_errors_deg": numeric_metrics(masked(delta, ~recent_update)),
            "recent_large_update_valid_rows": int(np.sum(valid & recent_update)),
        }
    return pd.DataFrame(observed), met


def step_diagnostics(flight, mapped, start, warmup, origin, count):
    references = flight["TimeUS"].to_numpy(dtype=np.int64)
    formal = (references - start) / 1e6
    physical = warmup + (references - origin) / 1e6
    grid = mapped["grid"]
    cmd_ok = mapped["mode_valid"] & mapped["valid_packet"]
    att_t = mapped["sim_att_time"] - mapped["step_s"]
    native_idx, inside = prior_sample(
        grid, att_t + UPDATE_TOLERANCE_S, mapped["step_s"] * 1.1,
    )
    att_ok = inside & cmd_ok[native_idx]
    output = []
    for axis in AXES:
        field = f"Des{axis.capitalize()}"
        ref = flight[field].to_numpy()
        cmd = mapped["cmd"][f"request_{axis}_deg"].to_numpy()
        att = mapped["sim_att"][field].to_numpy()
        increments = angular_error(ref[1:], ref[:-1], axis)
        top = np.argsort(-abs(increments), kind="stable")[:count]
        for rank, i in enumerate(top, start=1):
            if abs(increments[i]) <= TARGET_TOLERANCE_DEG:
                break
            i += 1
            desired = ref[i]
            # If a subsequent flight target has already left this new
            # level, a later match is evidence for a different command.
            later = np.flatnonzero(abs(angular_error(ref[i+1:], desired, axis)) > TARGET_TOLERANCE_DEG)
            cutoff = physical[i+1+later[0]] if len(later) else physical[-1]
            base = physical[i]
            chosen_cmd = np.flatnonzero(cmd_ok & (grid >= base - 1e-10) & (grid < cutoff)
                                       & (abs(angular_error(cmd, desired, axis)) <= REQUEST_TOLERANCE_DEG))
            first_cmd = float(grid[chosen_cmd[0]]) if len(chosen_cmd) else None
            arrival = first_cmd if first_cmd is not None else base
            observed_att = att_ok & (att_t + UPDATE_TOLERANCE_S >= arrival) & (att_t < cutoff)
            matching_att = np.flatnonzero(
                observed_att & (abs(angular_error(att, desired, axis)) <= TARGET_TOLERANCE_DEG),
            )
            first_att = float(att_t[matching_att[0]]) if len(matching_att) else None
            output.append({
                "axis": axis, "rank": rank, "flight_TimeUS": int(references[i]),
                "flight_relative_s": float(formal[i]), "before_deg": float(ref[i-1]),
                "after_deg": float(desired), "step_deg": float(increments[i-1]),
                "new_level_window_s": float(cutoff-base),
                "scheduled_model_time_s": float(base), "first_sent_model_time_s": first_cmd,
                "send_delay_s": None if first_cmd is None else first_cmd-base,
                "native_ATT_candidates": int(np.sum(observed_att)),
                "native_ATT_first_matching_TimeUS": None if first_att is None else int(mapped["sim_att"]["TimeUS"].iloc[matching_att[0]]),
                "first_matching_ATT_model_time_s": first_att,
                "ATT_delay_from_send_s": None if first_att is None or first_cmd is None else first_att-first_cmd,
                "status": ("no_sent_match" if first_cmd is None else
                           "accepted_by_ATT" if first_att is not None else
                           "no_ATT_sample_before_next_change" if not np.any(observed_att) else
                           "ATT_did_not_reach_new_level"),
            })
    return output


def panel_series(ax, times, values, label, color, linestyle="-"):
    y = np.asarray(values, dtype=float)
    breaks = np.flatnonzero(np.diff(times) > 2 * nominal_interval(times)) + 1
    ax.plot(np.insert(times, breaks, np.nan), np.insert(y, breaks, np.nan),
            linestyle=linestyle, label=label, color=color, lw=1.1)


def draw_window(results, window, output):
    fig, axs = plt.subplots(3, 2, figsize=(14, 10), sharex=True, constrained_layout=True)
    labels = {"roll": "滚转", "pitch": "俯仰"}
    colors = {"project_original": "#096b83", "flightlog_matched": "#b1532c"}
    representative = results[0]["pairs"]
    t = representative["flight_relative_s"].to_numpy()
    for column, axis in enumerate(AXES):
        def series(row, values, label, color, linestyle="-"):
            panel_series(axs[row, column], t, values, label, color, linestyle)

        series(0, representative[f"flight_target_{axis}_deg"], "实飞目标", "#242526")
        series(1, representative[f"flight_estimate_{axis}_deg"], "实飞估计", "#242526")
        for result in results:
            pairs = result["pairs"]
            profile = result["profile"]
            name = PROFILES.get(profile, profile)
            color = colors.get(profile, "#506527")
            series(0, pairs[f"sim_request_{axis}_deg"], f"{name} 已发请求", color, ":")
            series(0, pairs[f"sim_target_{axis}_deg"], f"{name} 实际目标", color, "--")
            series(1, pairs[f"sim_estimate_{axis}_deg"], f"{name} 飞控估计", color)
            series(1, pairs[f"sim_truth_{axis}_deg"], f"{name} 模型真值", color, ":")
            series(2, pairs[f"sim_estimate_minus_flight_estimate_{axis}_deg"],
                   f"{name} 仿真估计减实飞估计", color)
        for row, name in enumerate(("飞控目标", "响应", "响应差")):
            ax = axs[row, column]
            ax.set_ylabel(f"{labels[axis]} {name} (°)")
            ax.grid(alpha=0.25)
            ax.legend(loc="best", fontsize=9)
        axs[2, column].set_xlabel("实飞片段起点后的时间 (s)")
    fig.suptitle(f"实飞姿态指令回放 ｜ {window} ｜ 原始实飞采样时刻")
    fig.savefig(output / f"{window}_replay_overlay.png", dpi=165)
    plt.close(fig)

    fig, axs = plt.subplots(2, 2, figsize=(14, 7), sharex=True, constrained_layout=True)
    for column, axis in enumerate(AXES):
        for result in results:
            pairs = result["pairs"]
            profile = result["profile"]
            name = PROFILES.get(profile, profile)
            color = colors.get(profile, "#506527")
            panel_series(axs[0,column], t, pairs[f"flight_target_minus_sim_target_{axis}_deg"],
                         f"{name} 实飞目标减仿真目标", color)
            panel_series(axs[0,column], t, pairs[f"flight_target_minus_sim_request_{axis}_deg"],
                         f"{name} 实飞目标减适配器请求", color, ":")
            panel_series(axs[1,column], t, pairs[f"sim_target_minus_sim_estimate_{axis}_deg"],
                         f"{name} 飞控目标减仿真估计", color)
        panel_series(axs[1,column], t, representative[f"flight_target_minus_flight_estimate_{axis}_deg"],
                     "实飞目标减实飞估计", "#242526", "--")
        for row in range(2):
            ax = axs[row,column]
            ax.grid(alpha=0.25)
            ax.legend(loc="best", fontsize=9)
        axs[0,column].set_ylabel(f"{labels[axis]} 指令生效差 (°)")
        axs[1,column].set_ylabel(f"{labels[axis]} 估计跟踪误差 (°)")
        axs[1,column].set_xlabel("实飞片段起点后的时间 (s)")
    fig.suptitle(f"实飞姿态指令回放 ｜ {window} ｜ 指令生效及跟踪误差")
    fig.savefig(output / f"{window}_replay_errors.png", dpi=165)
    plt.close(fig)

    if "flight_ctun_TAS_mps" not in representative or "flight_pos_Alt" not in representative:
        return
    fig, axes = plt.subplots(2, 1, figsize=(14, 6.5), sharex=True, constrained_layout=True)
    for ax, flight_signal, model_signal, ylabel, flight_label in (
        (axes[0], "flight_ctun_TAS_mps", "sim_airspeed_mps", "空速 (m/s)", "实飞估计真空速 (CTUN.As × E2T)"),
        (axes[1], "flight_pos_Alt", "sim_altitude_m", "海拔 (m)", "实飞估计海拔 (POS.Alt)"),
    ):
        panel_series(ax, t, representative[flight_signal], flight_label, "#242526")
        for result in results:
            profile = result["profile"]
            panel_series(ax, t, result["pairs"][model_signal], f"{PROFILES.get(profile, profile)} 模型真值",
                         colors.get(profile, "#506527"))
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.25)
        ax.legend(loc="best", fontsize=9)
    axes[1].set_xlabel("实飞片段起点后的时间 (s)")
    fig.suptitle(f"实飞姿态指令回放 ｜ {window} ｜ 空速与海拔条件")
    fig.savefig(output / f"{window}_replay_conditions.png", dpi=165)
    plt.close(fig)


def compare_one(run, root, output, clock_mapper=None):
    record, manifest, start, finish, origin, model_start, profile, window = replay_metadata(run)
    source = resolve_att(root, manifest["flight_att_csv"])
    flight = read_csv(source, ATT_COLUMNS)
    flight = flight.loc[flight["TimeUS"].between(start, finish)].reset_index(drop=True)
    flight_time = clock(flight, "TimeUS") / 1e6
    if not np.all(np.isfinite(flight[ATT_COLUMNS].to_numpy())):
        raise ValueError(f"Nonfinite native flight ATT fields in {source}")
    dt = nominal_interval(flight_time)
    if max(np.diff(flight_time)) > 2 * dt:
        raise ValueError(f"Reference window contains a native ATT gap larger than 2 periods in {source}")
    warmup = float(record["actual_warmup_s"])
    pairs, mapped = pair_signals(run, flight, start, origin, model_start, warmup, clock_mapper)
    if not record.get("critical_parameter_readback_pass", False):
        raise ValueError(f"Critical parameter readback unavailable or failed in {run}")
    flight_auxiliaries(root, manifest, pairs)
    append_errors(pairs)
    prefix = f"{window}_{profile}"
    pairs.to_csv(output / f"{prefix}_paired.csv", index=False, encoding="utf-8-sig")
    model_finish = model_start + (finish-start)/1e6
    rcin, rcin_summary = native_rc_evidence(run, mapped, model_start, model_finish)
    if not rcin.empty:
        rcin.to_csv(output / f"{prefix}_RCIN_native.csv", index=False, encoding="utf-8-sig")
    targets, targets_summary = native_target_evidence(mapped, model_start, model_finish)
    targets.to_csv(output / f"{prefix}_target_native.csv", index=False, encoding="utf-8-sig")
    steps = step_diagnostics(flight, mapped, start, warmup, origin, count=5)
    pd.DataFrame(steps).to_csv(output / f"{prefix}_largest_target_updates.csv",
                              index=False, encoding="utf-8-sig")
    coverage = {key: int(pairs[key].sum()) for key in (
        "cmd_valid", "packet_valid", "sim_att_valid", "sim_truth_valid",
    )}
    summary = {
        "window": window, "profile": profile, "run_directory": str(run),
        "run_status": record["status"], "flight_att_csv": str(source),
        "flight_start_time_us": start, "flight_end_time_us": finish,
        "flight_replay_origin_time_us": origin, "model_analysis_start_s": model_start,
        "actual_warmup_s": warmup,
        "flight_native_rows": len(flight), "coverage": coverage,
        "flight_ATT_hz": 1 / dt, "firmware_ATT_hz": 1 / mapped["att_interval_s"],
        "model_grid_hz": 1 / mapped["step_s"], "flight_ekf_counts": ekf_counts(pairs["flight_ekf"]),
        "sim_ekf_counts_on_flight_times": ekf_counts(pairs["sim_ekf"]),
        "clock_age_s": {name: numeric_metrics(pairs[name]) for name in ("cmd_age_s", "sim_ATT_age_s")},
        "RCIN_native_evidence_us": rcin_summary,
        "native_ATT_target_evidence": targets_summary, **mapped["packet_info"],
    }
    conditions = {}
    for signal in ("flight_ctun_TAS_mps", "flight_arsp_Airspeed", "flight_pos_Alt", "sim_airspeed_mps", "sim_altitude_m"):
        if signal in pairs:
            valid = pairs[signal].dropna()
            if len(valid):
                conditions[signal] = {
                    "samples": len(valid), "minimum": float(valid.min()),
                    "maximum": float(valid.max()), "median": float(valid.median()),
                }
    summary["condition_ranges_on_flight_times"] = conditions
    return {"pairs": pairs, "profile": profile, "summary": summary, "window": window,
            "signature": (start, finish, origin)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tracking-root", required=True, type=Path)
    parser.add_argument("--run", action="append", required=True, type=Path,
                        help="Run directory, relative to TRACKING_ROOT/results or absolute")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    root = args.tracking_root.resolve(strict=True)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    font = Path(os.environ.get("WINDIR", "")) / "Fonts" / "msyh.ttc"
    if font.is_file():
        fm.fontManager.addfont(str(font))
        plt.rcParams["font.family"] = fm.FontProperties(fname=str(font)).get_name()
    plt.rcParams["axes.unicode_minus"] = False

    by_window = {}
    for run in args.run:
        path = run if run.is_absolute() else root / "results" / run
        result = compare_one(path.resolve(strict=True), root, output)
        by_window.setdefault(result["window"], []).append(result)
    rows, summaries, shared = [], [], []
    for window, results in by_window.items():
        profiles = [r["profile"] for r in results]
        if len(set(profiles)) != len(profiles):
            raise ValueError(f"Duplicate profile for {window}")
        anchor = results[0]
        pairs = anchor["pairs"]
        shared_mask = np.ones(len(pairs), dtype=bool)
        for result in results:
            other = result["pairs"]
            if (
                result["signature"] != anchor["signature"]
                or not pairs["flight_TimeUS"].equals(other["flight_TimeUS"])
                or not pairs[[f"flight_{kind}_{axis}_deg" for axis in AXES for kind in ("target", "estimate")]].equals(
                    other[[f"flight_{kind}_{axis}_deg" for axis in AXES for kind in ("target", "estimate")]])
            ):
                raise ValueError(f"Profiles have different flight input samples for {window}")
            shared_mask &= other["sim_att_valid"].to_numpy() & other["sim_truth_valid"].to_numpy()
        for result in results:
            pairs = result["pairs"]
            profile = result["profile"]
            rows.extend(paired_metrics(pairs, profile, window, np.ones(len(pairs), dtype=bool), "native_flight_window"))
            rows.extend(paired_metrics(pairs, profile, window, shared_mask, "shared_valid_rows"))
            summaries.append(result["summary"])
        shared.append({"window": window, "profiles": profiles,
                       "total_flight_rows": len(pairs), "shared_rows": int(shared_mask.sum())})
        draw_window(results, window, output)
    pd.DataFrame(rows).to_csv(output / "replay_metrics.csv", index=False, encoding="utf-8-sig")
    summary = {
        "alignment": (
            "Run model t = actual warmup + (flight TimeUS - replay origin TimeUS)/1e6. "
            "Model/command clocks joined on exact rounded native ticks; the last prior tick is used "
            "on each original flight ATT time (no extrapolation and no hold across detected gaps). "
            "SITL ATT attached on command ticks using previous native ATT, at most two ATT intervals, "
            "with a 1 ms scheduler rounding allowance. No fitted shift or cross-gap interpolation."
        ),
        "mismatch": (
            "0.2 degrees acceptance diagnostic only. Native RCIN comparison tolerates scheduler rounding; "
            "its sampling and firmware scheduler do not give an exact command receipt latency. "
            "Recent large updates are requests changing by over 0.2 degrees within one native ATT period "
            "plus one command-grid period of the observation."
        ),
        "shared_windows": shared,
        "runs": summaries,
    }
    (output / "replay_comparison.json").write_text(
        json.dumps(summary, ensure_ascii=False, allow_nan=False, indent=2), encoding="utf-8"
    )
    print(f"Compared {len(summaries)} run(s) across {len(shared)} replay window(s).")


if __name__ == "__main__":
    main()
