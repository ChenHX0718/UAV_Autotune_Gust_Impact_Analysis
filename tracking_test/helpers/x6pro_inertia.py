"""Screen spanwise inertia changes under fixed X6 Pro control. T1 and T2 only."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from x6pro_report import EV, rms
from x6pro_tau import check_motion, event_metrics, read, sample_table
from x6pro_tau_replay import (BASE, ORIGIN, START, END, analyze, capture, check_baseline,
                               command_table, controls, digest, flight_reference, same_inputs,
                               write_json)
from x6pro_pwm import check_coverage, window_stats

POINTS = (-30, -20, -15, -10, -5, -2, 0, 2, 5, 10, 15, 20, 30)
LEGACY = np.array([[7.533, 0, -.03595], [0, 1.15, 0], [-.03595, 0, 8.634]])
AR20 = read(Path(__file__).resolve().parents[2] / "model/aircraft/UAV_A/input/aero_data/AR20_lateral.json")
NOMINAL = np.array(AR20["inertia"])
PWM_SHA = "20cf3d84da39f960d865cbc3b038a4c990f759337704e57c67adce07d3b60e45"
STEPS = (0, 10, 0, -10, 0)
RATE = 50
TURN = EV - ORIGIN
LIMITS = dict(peak_change_pct=10, peak_shift_ms=60, max_roll_diff_deg=1,
              rmse_change_pct=10, rise_change_pct=15, settle_change_pct=20,
              overshoot_change_pp=5)
COLUMNS = ["time_s", "request_roll_deg", "true_roll_deg", "roll_rate_deg_s",
           "airspeed_mps", "outside_aero_table_support", "servo_saturated",
           "C1", "C5", "aileron_left_deg", "aileron_right_deg", "aileron_sample_offset_ms"]


def inertia(pct, nominal=NOMINAL):
    if pct not in POINTS:
        raise ValueError("Unexpected inertia point")
    matrix = nominal + np.diag([1., 0., 1.]) * (.01 * pct * nominal[0, 0])
    eig = np.linalg.eigvalsh(matrix)
    if eig[0] <= 0 or eig[0] + eig[1] < eig[2]:
        raise ValueError("Infeasible principal moments")
    return matrix


def cases(nominal=NOMINAL):
    rows = []
    for i, pct in enumerate(POINTS, 1):
        m = inertia(pct, nominal)
        a, b, c = np.linalg.eigvalsh(m)
        rows.append(dict(case=f"A{i:02d}", pct=pct, Ix=m[0, 0], Iy=m[1, 1], Iz=m[2, 2],
                         xz=m[0, 2], triangle_margin_kgm2=a+b-c))
    return rows


def flight_pwm():
    path = BASE / "flight_aileron_pwm.csv"
    if digest(path) != PWM_SHA:
        raise ValueError("The flight PWM reference changed")
    data = pd.read_csv(path)
    t, pwm = data.TimeUS.to_numpy(), data[["C1", "C5"]].to_numpy()
    check_coverage(t, pwm, round(1e6*START), round(1e6*END), 60000)
    return t, pwm


def check_parameters(run, params, rec, meta):
    if (rec["status"] != "complete" or not rec["dataflash_export_pass"]
            or rec["actual_warmup_s"] != 20 or rec["profile"] != "x6pro_native"
            or rec["packet_invalid"] or rec["packet_dropped"]
            or rec["gyro_filter_hz"] != 20 or rec["native_rate_readback"] != 1000
            or rec["sitl"]["commit"] != meta["commit"] or rec["flight_parameter_count"] != 202
            or not rec["flight_parameters_verified"] or not rec["critical_parameter_readback_pass"]
            or rec["gust_enabled"] or any(rec["wind_ned_mps"]) or rec["mass_kg"] != 11.926
            or rec["actuator_fidelity"] != "ENGINEERING" or rec["sensor_fidelity"] != "NATIVE_SITL"):
        raise ValueError(f"Unverified or incomplete run {run}")
    for file in ("parameter_readback.csv", "internal_PARM.csv"):
        values = pd.read_csv(run / file).groupby("Name").Value.last()
        for name, target in {**params, "SIM_RATE_HZ": 1000, "SIM_WIND_SPD": 0, "SIM_WIND_TURB": 0}.items():
            if not np.isclose(values.get(name, np.nan), target, rtol=1e-6, atol=1e-6):
                raise ValueError(f"{run}: {name} mismatch in {file}")


def load_run(run, row, task, common, archived=False):
    """Check independent simulator evidence before computing any performance score."""
    meta, cfg = check_baseline()
    params = controls()
    rec, init, link, test = (read(run / f"{s}.json") for s in
                             ("run_record", "initial_conditions", "link_config", "config"))
    check_parameters(run, params, rec, meta)
    nominal = LEGACY if rec.get("lateral_model","XFLR5") == "XFLR5" else NOMINAL
    if nominal is NOMINAL:
        if rec["lateral_model"] != "AR20" or not same_inputs(rec["ar20_lateral"], AR20):
            raise ValueError(f"Unexpected AR20 data in {run}")
    expected = inertia(row["pct"], nominal)
    np.testing.assert_allclose(expected[0,0], row["Ix"], rtol=0, atol=1e-10)
    if archived:
        if task != "T1" or row["pct"] or run.name != meta["cases"]["35"]["name"]:
            raise ValueError("Only the original turn is available in the local archive")
    else:
        if (rec["test"] != task+"_"+row["case"] or test["name"] != rec["test"]
                or test["inertia_pct"] != row["pct"] or rec["inertia_pct"] != row["pct"]
                or init["inertia_pct"] != row["pct"] or rec["actuator_delay_s"][1:3] != [.004]*2
                or rec["actuator_time_constant_s"] != [0, .035, .035, .035, .035]):
            raise ValueError(f"Incorrect case or actuator settings in {run}")
        np.testing.assert_allclose(rec["principal_moments_kgm2"], np.linalg.eigvalsh(expected),
                                   rtol=0, atol=1e-10)
    for values in rec, init:
        np.testing.assert_allclose(values["inertia_kgm2"], expected, rtol=0, atol=1e-11)
    for key in ("inertia_pct", "inertia_kgm2", "principal_moments_kgm2"):
        init.pop(key, None)
    duration = cfg["duration_s"] if task == "T1" else 50
    if (link.pop("duration_s") != duration or test["duration_s"] != duration
            or not same_inputs(test["initial"], cfg["initial"]) or link["step_s"] != .02):
        raise ValueError(f"Initialization mismatch in {run}")
    invariant = (init, link, digest(run / "parameter_snapshot.param"),
                 rec["sitl"]["binary_sha256"], digest(run / "UAV_Autotune_Model_4Axis.slx"))
    if common.setdefault("inputs", invariant) != invariant:
        raise ValueError(f"Model, initial state, controller or binary changed in {run}")
    if task == "T1":
        schedule = command_table(cfg)
    else:
        t = np.arange(duration*RATE+1)/RATE
        schedule = np.column_stack([t, np.array(STEPS)[np.minimum((t//10).astype(int), 4)],
                                    np.full_like(t, rec["trim_pitch_deg"])])
    np.testing.assert_allclose(pd.read_csv(run / "command_schedule.csv").to_numpy(), schedule,
                               rtol=0, atol=1e-9)
    trace = pd.read_csv(run / "trace.csv")
    native = pd.read_csv(run / "native_link.csv")
    if native.loc[native.model_frame > 0, "model_frame"].duplicated().any():
        raise ValueError(f"Duplicate model frames in {run}")
    native = native.drop_duplicates("model_frame", keep="last")
    packets = pd.read_csv(run / "packet_trace.csv")
    if (len(native) != len(trace)+1 or len(packets) != len(trace)
            or not np.array_equal(native.model_frame, np.arange(len(native)))
            or not np.array_equal(packets.frame_count, np.arange(1, len(packets)+1))
            or not (np.diff(native.native_frame) == 20).all()
            or not (native.iloc[1:].native_rate_field == 1000).all()):
        raise ValueError(f"Missing or unaligned controller data in {run}")
    raw = native.iloc[1:]
    np.testing.assert_allclose(raw.json_timestamp_s, trace.model_time_s+.02, atol=1e-8, rtol=0)
    for key, side in (("C1", "left"), ("C5", "right")):
        np.testing.assert_array_equal(raw["plant_"+key], trace[f"aileron_{side}_pwm_us"])
        trace[key] = raw[key].to_numpy()
    # Inspect the exported frame number, never fit a time shift to the response.
    exported = pd.read_csv(run / "simulation_data.csv", usecols=["protocol_frame_count"])
    offset = trace.native_frame_count.to_numpy() - exported.protocol_frame_count.to_numpy()
    if not np.isin(offset, [0, 1]).all():
        raise ValueError(f"Unexpected previous-hold sampling offset in {run}")
    trace["aileron_sample_offset_ms"] = -5 * offset
    feedback = pd.read_csv(run / "feedback_trace.csv")
    np.testing.assert_allclose(feedback.sim_time_s, trace.model_time_s, rtol=0, atol=1e-8)
    np.testing.assert_allclose(np.degrees(feedback.roll_rad), trace.true_roll_deg, rtol=0, atol=1e-5)
    np.testing.assert_allclose(np.degrees(feedback.gyro_x_rad_s), trace.roll_rate_deg_s, rtol=0, atol=1e-5)
    formal = trace.loc[trace.time_s >= 0]
    np.testing.assert_allclose(formal[["time_s", "request_roll_deg", "request_pitch_deg"]], schedule,
                               rtol=0, atol=1e-8)
    if (len(formal) != rec["requested_formal_samples"]
            or formal.valid_for_metrics.sum() != rec["valid_formal_samples"]):
        raise ValueError(f"Inconsistent coverage record in {run}")
    # T2 uses five equal half-open holds. At exactly 50 s the last ATT sample
    # can be stale because the firmware log closes. Never pad the end or drop
    # a missing sample from inside the 5 x 500 control frames.
    if task == "T2":
        formal = formal[formal.time_s < 50]
        np.testing.assert_allclose(formal.time_s, np.arange(2500)/RATE, rtol=0, atol=1e-9)
    if (not formal.valid_for_metrics.eq(1).all() or not np.isfinite(formal[COLUMNS]).all().all()
            or not formal[["C1", "C5"]].apply(lambda s: s.between(1100, 1900)).all().all()):
        raise ValueError(f"Invalid formal samples in {run}")
    lo, hi = (START-ORIGIN, END-ORIGIN) if task == "T1" else (0, duration)
    check_motion(trace, 35, lo, hi, previous_tick=(offset == 1),
                 limits_deg=rec.get("aileron_limits_deg"))
    frame = formal.loc[formal.time_s.between(lo, hi), COLUMNS].reset_index(drop=True)
    extra = None
    if task == "T1":
        arrays = capture(run, 35, params, cfg)
        extra = flight_comparison(row, run.name, arrays, frame)
    return frame, extra


def flight_comparison(row, name, arrays, frame):
    """Observations on the prior DataFlash clock stay outside the pass/fail calculation."""
    flight = flight_reference()
    _, _, signals, stats, _, _, peaks = analyze(35, name, arrays, flight, 20)
    event = event_metrics(signals, EV)
    event.update(case=row["case"], pct=row["pct"], **peaks,
                 p_rmse_3s=stats["imup_vs_flight_3s_rmse"], roll_rmse_3s=stats["roll_3s_rmse"],
                 p_rmse_17s=stats["imup_vs_flight_rmse"], roll_rmse_17s=stats["roll_rmse"])
    ft, fp = flight_pwm()
    st = np.rint((frame.time_s.to_numpy()+ORIGIN)*1e6).astype(np.int64)
    for i, channel in enumerate(("C1", "C5")):
        for label, start, end in (("3s", EV, EV+3), ("17s", START, END)):
            metrics = window_stats(ft, fp[:, i], st, frame[channel].to_numpy(),
                                   round(1e6*start), round(1e6*end), round(1e6*EV),
                                   channel, controls()[f"SERVO{channel[1]}_TRIM"])
            event[f"{channel}_rmse_{label}_us"] = metrics["rmse"]
    return event, sample_table(row["case"], signals, START, END, EV)

def longest(mask):
    edges = np.flatnonzero(np.diff(np.r_[0, np.asarray(mask, dtype=int), 0]))
    return int((edges[1::2]-edges[::2]).max(initial=0))


def oscillation(err):
    # Flag at least three full cycles with excursions beyond both sides of a 0.5° band.
    centered = err - np.median(err)
    signs = np.sign(centered[np.abs(centered) >= .5])
    return bool(np.count_nonzero(np.diff(signs)) >= 6)


def crossing(t, z, level):
    hit = np.flatnonzero(z >= level)
    if not len(hit):
        return None
    i = hit[0]
    if i == 0:
        return float(t[0])
    return float(t[i-1]+(level-z[i-1])*(t[i]-t[i-1])/(z[i]-z[i-1]))


def event(frame, start, direction, initial=None):
    is_step = initial is not None
    end = start + (10 if is_step else 3)
    mask = (frame.time_s >= start) & (frame.time_s < end)
    part = frame.loc[mask]
    t = part.time_s.to_numpy()-start
    p = part.roll_rate_deg_s.to_numpy()
    index = int(np.argmax(direction*p))
    result = dict(start_s=start, peak_deg_s=float(p[index]), time_ms=1000*float(t[index]))
    if is_step:
        u = direction*(part.true_roll_deg.to_numpy()-initial)
        t10, t90 = (crossing(t, u, threshold) for threshold in (1., 9.))
        out = np.flatnonzero(np.abs(u-10) > .5)
        j = out[-1]+1 if len(out) else 0
        result.update(command_deg=initial+direction*10,
                      rise_s=None if t90 is None else t90-t10,
                      settle_s=float(t[j]) if j < len(t) and t[-1]-t[j] >= 1-1e-9 else None,
                      overshoot_pct=max(0., float(u.max()-10)*10))
    return result


def characterize(frame, task):
    error = (frame.true_roll_deg-frame.request_roll_deg).to_numpy()
    if task == "T1":
        events = [event(frame, TURN, -1)]
        # The final 4 s of the turn contain no large command reversal.
        oscillatory = oscillation(error[-4*RATE:])
    else:
        events = [event(frame, k*10, np.sign(b-a), a)
                  for k, (a, b) in enumerate(zip(STEPS, STEPS[1:]), 1)]
        oscillatory = any(oscillation(error[(k*10-4)*RATE:k*10*RATE]) for k in range(1, 6))
    saturated = (frame.servo_saturated.eq(1) | frame.C1.isin([1100, 1900])
                 | frame.C5.isin([1100, 1900]))
    return dict(rmse_deg=rms(error), saturation_s=longest(saturated)/RATE,
                oscillation=oscillatory, min_Va=frame.airspeed_mps.min(),
                max_Va=frame.airspeed_mps.max(), outside_table_pct=100*frame.outside_aero_table_support.mean()), events


def change(value, ref):
    if value is None or ref is None or ref <= 0:
        return None
    return 100*(value/ref-1)


def compare(row, task, frame, baseline):
    """Compare corresponding transitions separately, then keep the worst degradation."""
    np.testing.assert_allclose(frame[["time_s", "request_roll_deg"]], baseline[["time_s", "request_roll_deg"]],
                               rtol=0, atol=1e-9)
    obs, events = characterize(frame, task)
    ref, standard = characterize(baseline, task)
    deltas = np.abs(frame.true_roll_deg.to_numpy()-baseline.true_roll_deg.to_numpy())
    result = dict(case=row["case"], pct=row["pct"], task=task, **obs,
                  max_roll_diff_deg=float(deltas.max()), max_roll_diff_at_s=float(frame.time_s.iloc[deltas.argmax()]),
                  rmse_change_pct=change(obs["rmse_deg"], ref["rmse_deg"]))
    keys = ["peak_change_pct", "peak_shift_ms"]
    if task == "T2":
        keys += ["rise_change_pct", "settle_change_pct", "overshoot_change_pp"]
    for v, b in zip(events, standard):
        v.update(case=row["case"], pct=row["pct"], task=task)
        diff = change(abs(v["peak_deg_s"]), abs(b["peak_deg_s"]))
        v.update(peak_change_pct=abs(diff) if diff is not None else None,
                 peak_shift_ms=abs(v["time_ms"]-b["time_ms"]))
        if task == "T2":
            v.update(rise_change_pct=change(v["rise_s"], b["rise_s"]),
                     settle_change_pct=change(v["settle_s"], b["settle_s"]),
                     overshoot_change_pp=v["overshoot_pct"]-b["overshoot_pct"])
    for key in keys:
        values = [v[key] for v in events]
        result[key] = max(values) if None not in values else None
    failed = [key for key, limit in LIMITS.items() if key in result and
              (result[key] is None or result[key] > limit+1e-8)]
    if obs["saturation_s"] >= .5:
        failed.append("saturation_s")
    if obs["oscillation"]:
        failed.append("oscillation")
    result.update(passed=not failed, failed="|".join(failed))
    return result, events


def interval(rows):
    ordered = sorted(rows, key=lambda r:r["pct"])
    if [r["pct"] for r in ordered] != list(POINTS):
        raise ValueError("The full grid is required")
    lo = hi = POINTS.index(0)
    if ordered[lo]["passed"] is not True:
        return None
    while lo > 0 and ordered[lo-1]["passed"]:
        lo -= 1
    while hi+1 < len(ordered) and ordered[hi+1]["passed"]:
        hi += 1
    return [POINTS[lo], POINTS[hi]]


def main(campaign, partial=False):
    checks, transitions, comparisons, samples, series = [], [], [], [], []
    provenance, common, results = {}, {}, {}
    flight = flight_reference()
    comparisons.append(dict(case="F", **event_metrics(flight, EV)))
    samples.append(sample_table("F", flight, START, END, EV))
    # Pre-AR20 checkpoints keep their original nominal matrix. Never combine campaigns.
    name = (campaign / "T1_A07.txt").read_text(encoding="utf-8-sig").strip()
    if Path(name).name != name or not name.endswith("_T1_A07_x6pro_native"):
        raise ValueError("Invalid nominal checkpoint")
    reference = read(campaign.parent / name / "run_record.json")
    grid = cases(NOMINAL if reference.get("lateral_model")=="AR20" else LEGACY)
    for row in sorted(grid, key=lambda x: abs(x["pct"])):
        for task in ("T1", "T2"):
            key = task+"_"+row["case"]
            ref = campaign / (key+".txt")
            if not ref.is_file() and partial:
                continue
            name = ref.read_text(encoding="utf-8-sig").strip()
            if Path(name).name != name or not name.endswith("_"+key+"_x6pro_native"):
                raise ValueError(f"Invalid run index in {ref}")
            print("Checking", name, flush=True)
            frame, extra = load_run(campaign.parent / name, row, task, common)
            if not row["pct"]:
                results[task] = frame
            record, events = compare(row, task, frame, results[task])
            checks.append(record)
            transitions.extend(events)
            series.append(frame.assign(case=row["case"], task=task))
            provenance[key] = name
            if extra:
                comparisons.append(extra[0])
                samples.append(extra[1])
    if not checks:
        raise ValueError("No complete simulations available")
    paired = []
    for row in grid:
        scores = {c["task"]:c for c in checks if c["case"] == row["case"]}
        if len(scores) == 2:
            paired.append(dict(**row, T1=scores["T1"]["passed"], T2=scores["T2"]["passed"],
                               passed=all(v["passed"] for v in scores.values()),
                               failed=" ".join(k+":"+v["failed"] for k, v in scores.items() if v["failed"])))
    bounds = interval(paired) if len(paired) == len(POINTS) else None
    out = campaign / "progress" if partial else campaign
    out.mkdir(exist_ok=True)
    for name, items in (("summary", paired), ("performance", checks), ("events", transitions),
                        ("flight_comparison", comparisons)):
        if items:
            pd.DataFrame(items).sort_values("pct", kind="stable", na_position="first").to_csv(
                out / ("inertia_"+name+".csv"), index=False, float_format="%.10g")
    pd.concat(samples).to_csv(out / "inertia_flight_samples.csv", index=False, float_format="%.7f")
    pd.concat(series).to_csv(out / "inertia_plant.csv", index=False, float_format="%.10g")
    write_json(out / "provenance.json", dict(runs=provenance, passed_grid_bounds_pct=bounds,
               binary_sha256=common["inputs"][3], commit=check_baseline()[0]["commit"],
               model_sha256=common["inputs"][4], parameter_sha256=common["inputs"][2],
               limits=LIMITS, pwm_sha256=PWM_SHA))
    if not partial:
        from x6pro_inertia_report import render
        render(out)
    print(f"{len(checks)}/26 verified. Grid bounds (%): {bounds}. {out}")
    return paired


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", required=True, type=Path)
    parser.add_argument("--partial", action="store_true", help="Only validate completed runs")
    args = parser.parse_args()
    main(args.campaign.resolve(), args.partial)
