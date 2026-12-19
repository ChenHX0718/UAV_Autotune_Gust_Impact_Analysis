"""Build a self-contained Chinese offline report from the verified signal and metric tables."""
import argparse
import json
from pathlib import Path

import pandas as pd

from x6pro_inertia import TURN, EV, flight_pwm, read, POINTS


def records(df):
    return json.loads(df.to_json(orient="records", double_precision=8))


def render(out):
    def table(name):
        return pd.read_csv(out / f"inertia_{name}.csv")
    meta = read(out / "provenance.json")
    grid = table("summary")
    if tuple(grid.pct) != POINTS or len(meta["runs"]) != 26:
        raise ValueError("Expected 26 verified runs")
    results = table("performance")
    data = dict(grid=records(grid), metrics=records(results), events=records(table("events")),
                compare=records(table("flight_comparison")), limits=meta["limits"],
                bounds=meta["passed_grid_bounds_pct"], model=meta["model_sha256"][:12],
                binary=meta["binary_sha256"][:12], turn=TURN, curves={"T1": {}, "T2": {}, "log": {}})
    plant = table("plant")
    for (task, case), g in plant.groupby(["task", "case"]):
        signals = {}
        for key, col in (("p", "roll_rate_deg_s"), ("roll", "true_roll_deg"),
                         ("C1", "C1"), ("C5", "C5"), ("target", "request_roll_deg")):
            if key == "target" and case != "A07":
                continue
            signals[key] = g[col].round(5).tolist()
        data["curves"][task][case] = signals
    log = data["curves"]["log"]
    for case, g in table("flight_samples").groupby("case"):
        log[case] = {}
        for key, col in (("p", "IMU0.GyrX_deg_s"), ("roll", "ATT.Roll_deg"), ("target", "ATT.DesRoll_deg")):
            s = g.loc[g.signal == col, ["from_reversal_s", "value"]]
            log[case][key] = s.round(6).to_numpy().tolist()
    t, pwm = flight_pwm()
    for i, key in enumerate(["C1", "C5"]):
        log["F"][key] = list(zip((t/1e6-EV).round(6).tolist(), pwm[:, i].tolist()))
    source = Path(__file__).with_name("x6pro_inertia.html.in").read_text(encoding="utf-8")
    payload = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    (out / "inertia.html").write_text(source.replace("@@DATA@@", payload), encoding="utf-8")
    print(out / "inertia.html")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("campaign", type=Path)
    render(cli.parse_args().campaign)
