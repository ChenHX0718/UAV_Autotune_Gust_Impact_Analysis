import unittest
import numpy as np
import pandas as pd

import x6pro_inertia as scan


def steps(tau=.25):
    t = np.arange(2501)/50
    request = np.array(scan.STEPS)[np.minimum((t//10).astype(int), 4)]
    y = np.zeros_like(t)
    for start, sign in zip((10, 20, 30, 40), (1, -1, -1, 1)):
        y += sign * 10 * (1-np.exp(-np.maximum(t-start, 0)/tau))
    return pd.DataFrame(dict(time_s=t, request_roll_deg=request, true_roll_deg=y,
                             roll_rate_deg_s=np.gradient(y, .02), C1=1530, C5=1470,
                             servo_saturated=0, airspeed_mps=13.5, outside_aero_table_support=1))


class TestInertia(unittest.TestCase):
    def test_physical(self):
        for row in scan.cases():
            self.assertGreater(row["triangle_margin_kgm2"], .046)
            np.testing.assert_allclose(row["Iz"]-row["Ix"], 1.10082)
            self.assertEqual(row["xz"], -.03591)
        self.assertEqual(scan.cases()[6]["Ix"], 7.53261)
        self.assertEqual(scan.cases(scan.LEGACY)[6]["Ix"], 7.533)
        self.assertEqual(scan.cases(scan.LEGACY)[6]["xz"], -.03595)
        with self.assertRaises(ValueError):
            scan.inertia(1)

    def test_references(self):
        ft, pwm = scan.flight_pwm()
        self.assertEqual(len(ft), len(pwm))
        self.assertEqual(len(scan.controls()), 202)
        with np.load(scan.BASE/"35ms.npz", allow_pickle=False) as data:
            res = scan.analyze(35, "reference", dict(data), scan.flight_reference(), 20)
        self.assertAlmostEqual(res[3]["p_min"], -48.05920676, places=5)
        self.assertAlmostEqual(res[3]["roll_3s_rmse"], 1.44578695, places=5)

    def test_signed_steps(self):
        f = steps()
        record, events = scan.compare(scan.cases()[6], "T2", f, f)
        self.assertTrue(record["passed"])
        self.assertEqual(len(events), 4)
        for e in events:
            self.assertAlmostEqual(e["rise_s"], .25*np.log(9), delta=.001)
            self.assertAlmostEqual(e["settle_s"], .76, places=7)
            self.assertLess(e["overshoot_pct"], 1e-6)

    def test_one_bad_transition_fails(self):
        f = steps()
        y = f.copy()
        y.loc[y.time_s.between(40.9, 41.1), "true_roll_deg"] = 1.3
        obs, _ = scan.compare(scan.cases()[3], "T2", y, f)
        for name in ("max_roll_diff_deg", "overshoot_change_pp", "settle_change_pct"):
            self.assertIn(name, obs["failed"])

    def test_unsettled_not_ignored(self):
        f = steps()
        y = f.copy()
        y.loc[y.time_s >= 49.9, "true_roll_deg"] = .6
        result, events = scan.compare(scan.cases()[9], "T2", y, f)
        self.assertIsNone(events[-1]["settle_s"])
        self.assertIn("settle_change_pct", result["failed"])

    def test_time_comparison_absolute(self):
        y = steps()
        x = y.copy()
        x.roll_rate_deg_s = x.roll_rate_deg_s.shift(4, fill_value=0.)
        for a, b in ((x, y), (y, x)):
            r, _ = scan.compare(scan.cases()[2], "T2", a, b)
            self.assertAlmostEqual(r["peak_shift_ms"], 80)
            self.assertIn("peak_shift_ms", r["failed"])

    def test_continuous_saturation(self):
        f = steps()
        y = f.copy()
        y.loc[0:23, "C5"] = 1900
        self.assertTrue(scan.compare(scan.cases()[3], "T2", y, f)[0]["passed"])
        y.loc[24, "C5"] = 1900
        self.assertFalse(scan.compare(scan.cases()[3], "T2", y, f)[0]["passed"])

    def test_oscillation(self):
        f = steps()
        y = f.copy()
        y.loc[y.time_s > 46, "true_roll_deg"] += .7*np.sin(4*np.pi*y.time_s[y.time_s > 46])
        self.assertIn("oscillation", scan.compare(scan.cases()[1], "T2", y, f)[0]["failed"])

    def test_no_bridging_failed_points(self):
        rows = [dict(pct=v, passed=v not in (-10, 15)) for v in scan.POINTS]
        self.assertEqual(scan.interval(rows), [-5, 10])
        with self.assertRaises(ValueError):
            scan.interval(rows[:-1])

    def test_strict_equal_grid(self):
        f = steps()
        other = f.copy()
        other.loc[1000, "time_s"] += .02
        with self.assertRaises(AssertionError):
            scan.compare(scan.cases()[2], "T2", other, f)

    def test_previous_hold_tick_requires_frame_evidence(self):
        t = np.arange(51)/50
        a = np.exp(-.005/.035)
        prior = np.arange(len(t)) == 2
        ticks = 4*np.arange(len(t))-prior
        y = np.r_[0., 5.6-(5.6-.2*5.6*(1-a))*a**(ticks[1:]-1)]
        trace = pd.DataFrame(dict(time_s=t, model_time_s=t, aileron_left_pwm_us=1500,
                                  aileron_right_pwm_us=1500, aileron_left_deg=y, aileron_right_deg=-y))
        with self.assertRaises(ValueError):
            scan.check_motion(trace, 35, 0, 1)
        self.assertLess(max(scan.check_motion(trace, 35, 0, 1, previous_tick=prior)), 1e-10)


if __name__ == "__main__":
    unittest.main()
