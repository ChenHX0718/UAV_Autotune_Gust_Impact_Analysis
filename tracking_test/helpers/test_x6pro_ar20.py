"""Portable checks for the 2026-12-19 AR20 roll baseline, without MATLAB or raw flight logs."""
import json
from pathlib import Path
import unittest

import numpy as np
import pandas as pd

from x6pro_tau import event_metrics
from x6pro_tau_replay import EV, START, END, SIGNALS

TRACKING = Path(__file__).resolve().parents[1]
REPORT = TRACKING / "reports/ar20_20261219"
AIRCRAFT = TRACKING.parent / "model/aircraft/UAV_A/input/aero_data/AR20_lateral.json"


class TestAR20(unittest.TestCase):
    def test_installed_parameters(self):
        data = json.loads(AIRCRAFT.read_text(encoding="utf-8-sig"))
        source = pd.read_csv(REPORT / "parameters.csv").set_index("parameter")
        self.assertEqual(data["rows"], "beta,p,r,da,dr")
        self.assertEqual(data["columns"], "CY,Cl,Cn")
        self.assertEqual(data["rudder_sign"], -1)
        self.assertEqual(data["reference_speed_mps"], 13)
        self.assertEqual(data["mass_kg"], 11.926)
        for i, axis in enumerate(data["rows"].split(",")):
            for j, coeff in enumerate(data["columns"].split(",")):
                row = source.loc[coeff + "_" + axis]
                value = data["derivatives"][i][j]
                self.assertAlmostEqual(value, row.AR20_applied, places=8)
                self.assertAlmostEqual(value, row.AR20 * (-1 if axis == "dr" else 1), places=8)
        np.testing.assert_allclose(data["inertia"],
            [[7.53261, 0, -.03591], [0, 1.15016, 0], [-.03591, 0, 8.63343]], rtol=0, atol=1e-12)

    def test_recorded_clock(self):
        c = pd.read_csv(REPORT / "target_changes.csv").pivot(
            index="flight_time_s", columns="case", values="att_ms")
        self.assertEqual(len(c), 36)
        for case in ("Preview40", "Preview40_AR20"):
            np.testing.assert_allclose(c.Aileron20-c[case], 40, atol=1e-5)
            tick = pd.read_csv(REPORT / (case+"_ticks.csv"))
            flip = (tick.C1.diff()>50) & (tick.C5.diff()>50)
            self.assertAlmostEqual(tick.loc[flip, "from_reversal_ms"].iloc[0], 1.665, places=3)

    def test_closed_loop_metrics(self):
        samples = pd.read_csv(REPORT / "closed_loop_samples.csv")
        metrics = pd.read_csv(REPORT / "closed_loop_metrics.csv").set_index("case")
        def signals(case):
            frame = samples.loc[samples.case == case]
            return {key: frame.loc[frame.signal == label, ["flight_clock_s","value"]].to_numpy()
                    for key, label in SIGNALS.items()}
        flight = signals("Flight")
        for name in ("Flight","Aileron20","Preview40","Preview40_AR20"):
            sim = signals(name)
            for key, value in event_metrics(sim, EV).items():
                self.assertAlmostEqual(value, metrics.loc[name,key], places=4)
            if name == "Flight":
                continue
            for key, label in (("imup","p"),("roll","roll")):
                t, y = sim[key].T
                ft, fy = flight[key].T
                estimate = (np.interp(ft,t,y) if key == "imup" else
                            y[np.searchsorted(t,ft,side="right")-1])
                for duration, start, end in ((3,EV,EV+3),(17,START,END)):
                    err = (estimate-fy)[(ft>=start)&(ft<=end)]
                    self.assertAlmostEqual(np.mean(err**2)**.5,
                        metrics.loc[name,f"{label}_rmse_{duration}s"], places=5)


if __name__ == "__main__":
    unittest.main()
