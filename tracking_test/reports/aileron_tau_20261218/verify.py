"""Recalculate the published reversal metrics with Python's standard library."""
import csv
from bisect import bisect_right
from collections import defaultdict
from math import isclose, isfinite, sqrt
from pathlib import Path


HERE = Path(__file__).resolve().parent
CASES = ("F", "35", "50", "70", "100")
RATE, ROLL = "IMU0.GyrX_deg_s", "ATT.Roll_deg"
EVENT = 1517.770335


def read_csv(name):
    with (HERE / name).open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def read_series():
    rows = read_csv("turn_tau_samples.csv")
    curves = defaultdict(list)
    for row in rows:
        key = row["case"], row["signal"]
        t, value = float(row["flight_clock_s"]), float(row["value"])
        inside = 1513 <= t <= 1530
        if (not isfinite(t) or not isfinite(value)
                or row["in_turn_window"] != str(inside)
                or abs(t - EVENT - float(row["from_reversal_s"])) > 1e-7
                or (curves[key] and not 0 < t - curves[key][-1][0] <= .081)):
            raise ValueError(f"Bad sample for {key} at {t}")
        curves[key].append((t, value))
    expected = {(case, sig) for case in CASES for sig in (RATE, ROLL, "ATT.DesRoll_deg")}
    if len(rows) != 8524 or set(curves) != expected:
        raise ValueError("Unexpected case, signal or number of samples")
    return curves


def errors(flight, simulation, interpolate):
    times, values = zip(*simulation)
    for t, measured in flight:
        if not times[0] <= t <= times[-1]:
            raise ValueError(f"No simulation coverage at {t}")
        i = bisect_right(times, t) - 1
        estimate = values[i]
        if interpolate and t > times[i]:
            fraction = (t - times[i]) / (times[i + 1] - times[i])
            estimate += fraction * (values[i + 1] - values[i])
        yield t, (estimate - measured) ** 2


def reversal(points):
    return [(t, y) for t, y in points if EVENT <= t <= EVENT + 3]


def verify():
    curves = read_series()
    summary = read_csv("turn_tau_summary.csv")
    if [r["case"] for r in summary] != list(CASES):
        raise ValueError("Unexpected summary cases")
    checks = 0
    for row in summary:
        case = row["case"]
        metrics = {}
        for signal, label in ((RATE, "p"), (ROLL, "roll")):
            points = curves[case, signal]
            section = reversal(points)
            time, low = min(section, key=lambda pair: pair[1])
            metrics[label + "_min"] = low
            metrics[label + "_time_ms"] = 1000 * (time - EVENT)
            if signal == ROLL:
                for (t, y), (u, z) in zip(section, section[1:]):
                    if y > 0 >= z:
                        metrics["zero_ms"] = 1000 * (t - EVENT + (u - t) * y / (y - z))
                        break
                else:
                    raise ValueError(f"No roll reversal in {case}")
            if case != "F":
                squared = list(errors(curves["F", signal], points, signal == RATE))
                for span, pairs in (("3s", reversal(squared)), ("17s", squared)):
                    metrics[f"{label}_rmse_{span}"] = sqrt(sum(e for _, e in pairs) / len(pairs))
        for key, value in metrics.items():
            if not isclose(value, float(row[key]), abs_tol=1e-6, rel_tol=0):
                raise ValueError(f"{case} {key}: got {value}, expected {row[key]}")
            checks += 1
    print(f"PASS: {checks} metrics across flight and four simulated cases.")


if __name__ == "__main__":
    verify()
