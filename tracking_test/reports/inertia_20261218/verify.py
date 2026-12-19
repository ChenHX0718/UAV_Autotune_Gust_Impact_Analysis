"""Recompute the archived T1/T2 screening results without MATLAB or SITL."""
from pathlib import Path
import sys

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "helpers"))
import x6pro_inertia as scan


def check_table(name, rows, keys):
    expected = pd.read_csv(HERE / f"inertia_{name}.csv")
    if "failed" in expected:
        expected["failed"] = expected["failed"].fillna("")
    # T1 event time is rounded for CSV export. Compare it as a number, not an index.
    actual = pd.DataFrame(rows)
    pd.testing.assert_frame_equal(actual.sort_values(keys).reset_index(drop=True),
                                  expected.sort_values(keys).reset_index(drop=True),
                                  check_like=True, check_dtype=False, rtol=1e-6, atol=1e-6)


def main():
    meta = scan.read(HERE / "provenance.json")
    frames = pd.read_csv(HERE / "inertia_plant.csv")
    inputs = {(task, case): f.reset_index(drop=True)
              for (task, case), f in frames.groupby(["task", "case"], dropna=False)}
    if meta["limits"] != scan.LIMITS or set(meta["runs"]) != {f"{t}_{c}" for t, c in inputs}:
        raise ValueError("Screening thresholds or run index changed")
    if len(inputs) != 26 or not np.isfinite(frames[scan.COLUMNS]).all().all():
        raise ValueError("Incomplete plant data")
    summary, metrics, events = [], [], []
    for row in scan.cases():
        scores = {}
        for task in ("T1", "T2"):
            frame = inputs[task, row["case"]]
            grid = np.arange(500, 1351) if task == "T1" else np.arange(2500)
            np.testing.assert_allclose(frame.time_s, grid / scan.RATE, rtol=0, atol=1e-9)
            result, actions = scan.compare(row, task, frame, inputs[task, "A07"])
            scores[task] = result
            metrics.append(result)
            events.extend(actions)
        summary.append(dict(**row, **{t: s["passed"] for t, s in scores.items()},
                            passed=all(s["passed"] for s in scores.values()),
                            failed=" ".join(t + ":" + s["failed"] for t, s in scores.items()
                                            if not s["passed"])))
    check_table("summary", summary, ["case"])
    check_table("performance", metrics, ["case", "task"])
    check_table("events", events, ["case", "task", "start_s"])
    if scan.interval(summary) != meta["passed_grid_bounds_pct"]:
        raise ValueError("Grid bounds mismatch")
    print(f"Verified {len(metrics)} runs, {len(events)} events and {len(summary)} paired cases.")


if __name__ == "__main__":
    main()
