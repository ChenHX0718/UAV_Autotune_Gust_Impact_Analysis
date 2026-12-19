"""Checks for the servo verification and native-sample reversal statistics."""
import unittest

import numpy as np
import pandas as pd

from x6pro_tau import TAUS, check_motion, event_metrics, sample_table


class TauTests(unittest.TestCase):
    def test_two_sided_step(self):
        # 1500 us commands +/-5.6 deg. Only 20% reaches the first 5 ms update.
        t = np.arange(51)/50
        for tau in TAUS:
            a = np.exp(-5/tau)
            initial = .2 * 5.6 * (1-a)
            y = np.r_[0., 5.6-(5.6-initial)*a**(4*np.arange(1,len(t))-1)]
            tr = pd.DataFrame(dict(time_s=t, model_time_s=t, aileron_left_pwm_us=1500,
                                   aileron_right_pwm_us=1500, aileron_left_deg=y, aileron_right_deg=-y))
            self.assertLess(max(check_motion(tr, tau, 0, 1)), 1e-10)
            tr["aileron_left_deg"] = -y
            with self.assertRaises(ValueError):
                check_motion(tr, tau, 0, 1)

    def test_rescaled_aileron_travel(self):
        # Both signs, two internal knots and both end stops. The lag operates
        # on the rescaled target, never on a clipped original position.
        t = np.arange(51)/50
        a = np.exp(-5/35)
        for pwm, target in [(1007, -20), (1204, -20*15.65/30.55),
                            (1500, 20*5.6/37.85), (2029, 20)]:
            # Full-travel steps also hit the 370 deg/s rate limit.
            ticks = [0.]
            for tick in range(4*(len(t)-1)):
                demand = target*(.2 if tick == 0 else 1.)
                ticks.append(ticks[-1]+np.clip((demand-ticks[-1])*(1-a), -1.85, 1.85))
            y = np.array(ticks[::4])
            tr = pd.DataFrame(dict(time_s=t, model_time_s=t, aileron_left_pwm_us=pwm,
                                   aileron_right_pwm_us=pwm, aileron_left_deg=y, aileron_right_deg=-y))
            err = check_motion(tr, 35, 0, 1, limits_deg=[[-20,20],[-20,20]])
            self.assertLess(max(err), 1e-10)
            with self.assertRaises(ValueError):
                check_motion(tr, 35, 0, 1)

    def test_peak_stays_on_sample_and_zero_crossing_interpolates(self):
        tp = np.arange(-5, 165)/50
        ta = np.arange(-2, 85)/25
        p = (tp-.34)**2-23
        p[(tp < 0) | (tp > 3)] = -99
        curves = dict(imup=np.column_stack((tp, p)), roll=np.column_stack((ta, .49-ta)),
                      cmd=np.column_stack((ta, -np.sign(ta))))
        row = event_metrics(curves, 0)
        self.assertEqual(row["p_min"], -23)
        self.assertAlmostEqual(row["p_time_ms"], 340)
        self.assertAlmostEqual(row["zero_ms"], 490)
        table = sample_table("F", curves, 0, 3, 0)
        self.assertEqual(table.signal.value_counts()["IMU0.GyrX_deg_s"], 151)
        self.assertEqual(table.signal.value_counts()["ATT.Roll_deg"], 76)
        curves["roll"] = curves["roll"][::3]
        with self.assertRaises(ValueError):
            event_metrics(curves, 0)
