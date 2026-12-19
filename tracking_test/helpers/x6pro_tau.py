"""One-factor aileron time-constant sweep for the X6 Pro turn replay."""
import json
from pathlib import Path

import numpy as np
import pandas as pd

TAUS = (35, 50, 70, 100)


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def run_path(campaign, entry):
    """New lists are relative to the campaign. Recognize relocated legacy Windows lists."""
    name = entry.strip().replace(chr(92), "/")
    path = Path(name)
    if path.is_absolute() or name[1:3] == ":/":
        local = campaign.parent / path.name
        return local if local.is_dir() else path
    return (campaign / path).resolve()


def common_settings(run, tau):
    cfg = read(run / "config.json")
    init = read(run / "initial_conditions.json")
    if tau != 35:
        if (cfg.pop("aileron_tau_ms") != tau or init.pop("aileron_tau_ms") != tau
                or init.pop("actuator_time_constant_s") != [0, tau/1000, tau/1000, .035, .035]):
            raise ValueError(f"Unexpected actuator time constants in {run}")
    if (cfg["profile"] != "x6pro_native" or cfg["replay"]["output_label"] != "turn"
            or init["actuator_fidelity"] != "ENGINEERING"):
        raise ValueError(f"Unexpected configuration in {run}")
    return cfg, init


def verify_run(reference, run, tau, reference_tau=35):
    """Reject mixed flight windows, controller profiles, aircraft or binaries."""
    if common_settings(run, tau) != common_settings(reference, reference_tau):
        raise ValueError(f"Unmatched initialization in {run}")
    for file in ("link_config.json", "command_schedule.csv", "parameter_snapshot.param"):
        if (run / file).read_bytes() != (reference / file).read_bytes():
            raise ValueError(f"{file} differs in {run}")
    rec, ref = (read(p / "run_record.json") for p in (run, reference))
    # Repeated handshake packets at frame zero never advance the simulated clock.
    link = pd.read_csv(run / "native_link.csv")
    outer = pd.read_csv(run / "packet_trace.csv")
    if (any(rec["sitl"][k] != ref["sitl"][k] for k in ("commit", "binary_sha256"))
            or rec["actual_warmup_s"] != ref["actual_warmup_s"]
            or not rec["flight_parameters_verified"] or rec["gyro_filter_hz"] != 20
            or rec["packet_dropped"] or rec["packet_invalid"] or rec["formal_metric_coverage"] != 1
            or link.loc[link.model_frame > 0, "model_frame"].duplicated().any()
            or not (outer.duplicate_packets == rec["packet_duplicate"]).all()
            or not np.array_equal(outer.frame_count, np.arange(1, len(outer)+1))):
        raise ValueError(f"Firmware, timing or transport mismatch in {run}")


def check_motion(trace, tau, start, end, *, previous_tick=None, limits_deg=None):
    """Verify actual servo dynamics independently, including the archived 35 ms run.

    Use mapped plant PWM only for this check. Roll responses always come from
    each full Simulink/SITL closed loop and its own DataFlash data.
    """
    dt = .005
    fraction = 1 - np.exp(-dt / (tau * .001))
    knots = [1007, 1101, 1204, 1301, 1410, 1500, 1598, 1701, 1798, 1914, 2029]
    angles = [30.55, 22.75, 15.65, 7.75, 0, -5.6, -12.1, -18.85, -25.15, -32.1, -37.85]
    # Pre-travel-correction archives used the unscaled signed worksheet.
    # Never reinterpret those historical traces using today's aircraft file.
    if limits_deg is not None:
        limits_deg = np.asarray(limits_deg, dtype=float)
        if (limits_deg.shape != (2, 2) or not np.isfinite(limits_deg).all()
                or np.any(limits_deg[:, 0] >= 0) or np.any(limits_deg[:, 1] <= 0)):
            raise ValueError("Expected negative and positive travel for each aileron")
    mask = trace.time_s.between(start, end).to_numpy()
    if mask.sum() < (end-start)*50 or not np.allclose(np.diff(trace.model_time_s), 4*dt):
        raise ValueError("Incomplete plant PWM time grid")
    errors = []
    for side, sign in (("left", -1), ("right", 1)):
        curve = sign * np.asarray(angles)
        if limits_deg is not None:
            lo, hi = limits_deg[0 if side == "left" else 1]
            curve = curve * np.where(curve < 0, lo / curve.min(), hi / curve.max())
        pwm = trace[f"aileron_{side}_pwm_us"].to_numpy()
        measured = trace[f"aileron_{side}_deg"].to_numpy()
        held, last, position = 1410, 0., 0.
        expected = np.empty(len(pwm))
        prior = position
        for i, value in enumerate(pwm):
            # Some previous-hold exports sample one actuator tick early.
            # Only use this when independently established by the frame counter.
            expected[i] = prior if previous_tick is not None and previous_tick[i] else position
            if abs(value-held) > 5:
                held = value
            target = np.interp(held, knots, curve)
            for _ in range(4):
                prior = position
                step = fraction * (.2*target + .8*last - position)  # 4 ms delay
                position += max(-370*dt, min(370*dt, step))
                last = target
        errors.append(float(np.max(abs(expected[mask] - measured[mask]))))
    if not np.isfinite(errors).all() or max(errors) > 1e-5:
        raise ValueError(f"Both ailerons must follow the {tau} ms model, residuals {errors}")
    return errors


def event_metrics(s, event):
    row = {}
    for label, key in (("p", "imup"), ("roll", "roll")):
        time, y = np.asarray(s[key]).T
        t = time-event
        sel = np.flatnonzero((t >= 0) & (t <= 3))
        if (len(sel) < 2 or t[sel[0]] > .081 or t[sel[-1]] < 2.919
                or np.any(np.diff(t[sel]) <= 0) or np.max(np.diff(t[sel])) > .081):
            raise ValueError(f"Invalid reversal samples in {label}")
        i = sel[np.argmin(y[sel])]
        row[label+"_min"] = float(y[i])
        row[label+"_time_ms"] = float(1000*t[i])
        if key == "roll":
            cross = np.flatnonzero((t[:-1] >= 0) & (t[1:] <= 3) & (y[:-1] > 0) & (y[1:] <= 0))
            if not len(cross):
                raise ValueError("No roll reversal")
            j = cross[0]
            row["zero_ms"] = float(1000*(t[j]+(t[j+1]-t[j])*y[j]/(y[j]-y[j+1])))
    return row


def sample_table(case, signals, start, end, event):
    """Keep the two different DataFlash sample grids separate, with no resampling."""
    tables = []
    for key, signal in (("imup", "IMU0.GyrX_deg_s"), ("roll", "ATT.Roll_deg"),
                        ("cmd", "ATT.DesRoll_deg")):
        t, values = np.asarray(signals[key]).T
        inside = (t >= start) & (t <= end)
        mask = inside.copy()
        if case != "F":
            # Boundary values for the first held ATT and for IMU interpolation.
            i = np.flatnonzero(inside)
            mask[max(0, i[0]-1):i[-1]+2] = True
        tables.append(pd.DataFrame({"case": case, "signal": signal, "in_turn_window": inside[mask],
                                    "flight_clock_s": t[mask],
                                    "from_reversal_s": (t[mask] - event).round(7),
                                    "value": values[mask]}))
    return pd.concat(tables, ignore_index=True)


def aileron_metrics(run, trace, origin, event):
    """Find the unscaled controller output and achieved deflection separately."""
    link = pd.read_csv(run / "native_link.csv").drop_duplicates("model_frame", keep="last")
    rec = read(run / "run_record.json")
    # Same pre-travel-map PWM clock as the native source of the PWM panel.
    return actuator_peaks(trace, link, rec["actual_warmup_s"], origin, event)


def actuator_peaks(trace, link, warmup, origin, event):
    times = link.json_timestamp_s + origin - warmup - .02
    raw = link.loc[times.between(event, event+3)]
    if len(raw) < 149:
        raise ValueError(f"Missing raw PWM near reversal")
    result = {key+"_max_us": int(raw[key].max()) for key in ("C1", "C5")}
    relative = trace.time_s + origin - event
    for side in ("left", "right"):
        angle = trace.loc[relative.between(0, 3), f"aileron_{side}_deg"]
        i = angle.abs().idxmax()
        result[side+"_peak_deg"] = float(angle[i])
        result[side+"_peak_ms"] = float(relative[i]*1000)
    return result


def sweep(out, reference, data, baseline_stats, params, event, window, native_run, imu_metrics, flight):
    runs = [run_path(out, p) for p in (out/"tau_runs.txt").read_text(encoding="utf-8-sig").splitlines()
            if p.strip()]
    if len(set(runs)) != len(TAUS) or len(runs) != len(TAUS) or runs[0] != reference:
        raise ValueError("Expected the archived native baseline followed by three unique runs")
    orig, start, end = window
    cases = []
    for tau, run in zip(TAUS, runs):
        verify_run(reference, run, tau)
        trace = pd.read_csv(run/"trace.csv")
        left, right = check_motion(trace, tau, start-orig, end-orig,
                                   limits_deg=read(run/"run_record.json").get("aileron_limits_deg"))
        if tau == 35:
            s, stats = data["X"], baseline_stats
        else:
            print("Checking", tau, "ms", run.name, flush=True)
            sub = out/"tau_data"/f"{tau}ms"
            sub.mkdir(exist_ok=True, parents=True)
            s, stats, _, ti, imu, _ = native_run(run, "turn", sub, params, "X")
            imu_metrics(stats, "turn", flight, ti, imu)
        cases.append((tau, run.name, s, stats, left, right, aileron_metrics(run, trace, orig, event)))
    return summarize(out, data, cases, event, window)


def summarize(out, data, cases, event, window):
    """One set of calculations for archived signals and new closed-loop simulations."""
    if tuple(case[0] for case in cases) != TAUS:
        raise ValueError("Expected 35, 50, 70, 100 ms in order")
    _, start, end = window
    rows = [dict(case="F", **event_metrics(data["F"], event))]
    samples = [sample_table("F", data["F"], start, end, event)]
    curves = {}
    for tau, name, s, stats, left, right, peaks in cases:
        row = dict(case=str(tau), tau_ms=tau, path=name, **event_metrics(s, event),
                   p_rmse_3s=stats["imup_vs_flight_3s_rmse"], roll_rmse_3s=stats["roll_3s_rmse"],
                   p_rmse_17s=stats["imup_vs_flight_rmse"], roll_rmse_17s=stats["roll_rmse"],
                   left_check_deg=left, right_check_deg=right, target_ms=stats["target_negative_ms"],
                   plant_p_min=stats["p_min"], plant_time_ms=1000*stats["p_min_time"])
        row.update(peaks)
        extra = {}
        for key, label in (("imup", "p"), ("roll", "roll")):
            t, v = np.asarray(data["X"][key]).T
            t1, v1 = np.asarray(s[key]).T
            inside = (t >= max(start, t1[0])) & (t <= min(end, t1[-1]))
            u = t[inside]
            diff = np.interp(u, t1, v1) - v[inside]
            if tau != 35:
                extra[key] = s[key]
                extra["delta_"+key] = np.column_stack((u, diff)).round(7).tolist()
            for span, a, b in (("3s", event, event+3), ("17s", start, end)):
                mask = (u >= a) & (u <= b)
                row[label+"_max_abs_change_"+span] = float(np.max(np.abs(diff[mask])))
        if tau != 35:
            curves[str(tau)] = extra
        rows.append(row)
        samples.append(sample_table(str(tau), s, start, end, event))
    pd.concat(samples, ignore_index=True).to_csv(out/"turn_tau_samples.csv", encoding="utf-8-sig", index=False)
    pd.DataFrame(rows).to_csv(out/"turn_tau_summary.csv", encoding="utf-8-sig", index=False)
    return {"rows": rows, "series": curves}
