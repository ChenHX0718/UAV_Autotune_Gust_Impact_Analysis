"""Summarize the explicitly selected actual Simulink/SITL result folders."""

import argparse
import csv
import json
from pathlib import Path


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def run_summary(run):
    record = json.loads((run / "run_record.json").read_text(encoding="utf-8-sig"))
    metrics = {(row["axis"], row["comparison"]): row for row in read_csv(run / "metrics.csv")}
    context = {"profile": record["profile"], "test": record["test"], "run_directory": run.name,
               "status": record["status"], "stop_reason": record["stop_reason"]}
    result = dict(context, **{key: record.get(key, "") for key in (
        "actual_warmup_s", "model_time_s", "packet_dropped", "packet_duplicate",
        "packet_invalid", "critical_parameter_readback_pass", "valid_formal_samples"
    )})
    for axis in ("roll", "pitch"):
        for pair, label in (("controller_minus_truth", "control_error"),
                            ("request_minus_controller", "request_target_error"),
                            ("request_minus_truth", "end_to_end_error")):
            for value in ("rmse_deg", "max_abs_deg"):
                result[f"{axis}_{label}_{value}"] = metrics[(axis, pair)][value]
    steps = [dict(context, **row) for row in read_csv(run / "step_metrics.csv")]
    return result, steps


def summarize_profile_readbacks(results, cases):
    config = results.parent / "configs"
    mapping = {row["log_name"]: row for row in read_csv(config/"flightlog_parameter_mapping.csv")
               if row["profile_status"] == "selected"}
    evidence = []
    for case in cases:
        if case["profile"] != "flightlog_matched":
            continue
        path = results/case["run_directory"]/"parameter_validation.csv"
        actual = {row["Name"]: row for row in read_csv(path)} if path.is_file() else {}
        for name, log in mapping.items():
            value = actual.get(name, {})
            evidence.append({
                "test": case["test"], "run_directory": case["run_directory"], "parameter": name,
                "reference_log_values": log["effective_log_values"], "unit": log["firmware_unit"],
                "requested": value.get("Requested", ""), "sitl_readback": value.get("ReadBack", ""),
                "status": value.get("Detail", "READBACK_UNAVAILABLE"),
            })
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("runs", nargs="+")
    args = parser.parse_args()
    rows, steps = [], []
    for name in args.runs:
        if Path(name).name != name:
            raise SystemExit("Use names of completed run folders directly under --results")
        row, stages = run_summary(args.results / name)
        rows.append(row)
        steps.extend(stages)
    readbacks = summarize_profile_readbacks(args.results, rows)
    outputs = (
        ("baseline_comparison.csv", rows), ("baseline_step_comparison.csv", steps),
        ("flightlog_profile_readbacks.csv", readbacks),
    )
    for name, data in outputs:
        if data:
            with (args.results / name).open("w", encoding="utf-8-sig", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(data[0]))
                writer.writeheader()
                writer.writerows(data)


if __name__ == "__main__":
    main()
