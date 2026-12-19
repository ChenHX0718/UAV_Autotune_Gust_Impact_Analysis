"""Run with python -m unittest discover -s tracking_test/helpers -p test_x6pro_link.py."""
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from x6pro_link import NativeLink, SERVO, plant_pwm
from x6pro_parameters import ROOT, read_effective

with (ROOT/'configs/x6pro_controller.param').open(encoding='utf-8-sig') as f:
    PARAMS = {k:float(v) for k,v in csv.reader(line for line in f if not line.startswith('#'))}
CAL = [[1007,1410,2029,0],[1007,1410,2029,0],[980,980,1900,0],
       [1007,1410,2029,1],[1007,1410,2029,0]]

def plant(i):
    return json.dumps(dict(timestamp=i/50,rc={'rc_1':i},attitude=[0,0,math.pi*(-1)**i],
        quaternion=[0,0,0,(-1)**i],imu=dict(gyro=[i,0,0],accel_body=[0,0,-9.8]),
        velocity=[0,0,0],position=[0,i,0],velocity_wind=[0,0,0],airspeed=13))

class LinkTests(unittest.TestCase):
    def make(self,hz,timing_writer=None):
        cfg=dict(step_s=.02,plant_servo_map=CAL,native_rate_hz=hz)
        class Sink:
            def writerow(self,row):pass
        self.link=NativeLink(cfg,PARAMS,Sink(),timing_writer)
        self.packet=lambda k: SERVO.pack(18458,hz,k,1530,1350,900,1550,1470,*([1500]*11))
        self.link.reply(self.packet(0))

    def test_clocks(self):
        for hz in (50,1000):
            self.make(hz)
            n=hz//50
            for i in (1,2,3):
                data=self.link.submit(plant(i))
                for j in range(1,n+1):
                    frame=json.loads(data)
                    k=(i-1)*n+j
                    self.assertAlmostEqual(frame['timestamp'],k/hz)
                    self.assertAlmostEqual(frame['imu']['gyro'][0],max(1,k/n))
                    self.assertEqual(frame['rc']['rc_1'],max(1,i-int(j<n)))
                    self.assertEqual(abs(frame['quaternion'][3]),1.)
                    self.assertAlmostEqual(abs(frame['attitude'][2]),math.pi)
                    outer,data=self.link.reply(self.packet(k))
                    self.assertEqual(outer is not None,j==n)
                self.assertEqual(SERVO.unpack(outer)[1:8],(50,i,1410,1410,980,1410,1410))
                self.assertIsNone(data)

    def test_duplicate_and_lost_packet(self):
        self.make(1000)
        first=self.link.submit(plant(1))
        self.assertEqual(self.link.reply(self.packet(0)),(None,first))
        self.assertEqual(self.link.submitted,1)
        with self.assertRaises(RuntimeError):
            self.link.reply(self.packet(2))

    def test_native_timing_excludes_retransmits_and_holds_rc(self):
        import io
        sink=io.StringIO()
        self.make(1000,csv.writer(sink))
        for i in range(2):
            sent=self.link.submit(plant(i+1))
            self.assertEqual(self.link.reply(self.packet(20*i)),(None,sent))
            for j in range(1,21):
                self.link.reply(self.packet(20*i+j))
        rows=list(csv.DictReader(io.StringIO(sink.getvalue())))
        self.assertEqual(len(rows),40)
        self.assertEqual([int(r["sent_rc1_us"]) for r in rows],[1]*39+[2])
        for k,r in enumerate(rows,1):
            self.assertEqual(float(r["json_timestamp_s"]),k/1000)
            self.assertEqual(int(r["native_frame"]),k)
            self.assertEqual(int(r["substep"]),(k-1)%20+1)
            self.assertEqual((r["C1"],r["C5"]),("1530","1470"))

    def test_bad_time(self):
        self.make(1000)
        with self.assertRaises(RuntimeError):
            self.link.submit(plant(2))

    def test_initial_unpowered_channels(self):
        self.make(1000)
        outer,_=self.link.reply(SERVO.pack(18458,1000,0,*([0]*16)))
        self.assertEqual(SERVO.unpack(outer)[3:8],(1410,1410,980,1410,1410))

    def test_integer_clock_reconstruction(self):
        from x6pro_report import JsonClock
        with TemporaryDirectory() as folder:
            path=Path(folder)
            end=0.
            with (path/'tracking_command_trace.csv').open('w',encoding='utf-8') as f:
                f.write('json_time_s\n')
                for _ in range(2359):
                    end+=.02
                    f.write(str(end)+'\n')
            # Native TimeUS samples from the verified two turn runs.
            fast=JsonClock(path,1000)
            self.assertAlmostEqual(fast([35.102740])[0],35.112)
            self.assertAlmostEqual(JsonClock(path,50)([47.159988])[0],47.16)
            with self.assertRaises(ValueError):
                fast([35.102741])

    def test_raw_aileron_output_before_mapping(self):
        import io
        log = io.StringIO()
        self.make(1000)
        self.link.writer = csv.writer(log)
        self.link.submit(plant(1))
        for k in range(1,21):
            self.link.reply(SERVO.pack(18458,1000,k,1788,1350,900,1550,1770,*([1500]*11)))
        row = next(csv.reader(io.StringIO(log.getvalue())))
        self.assertEqual((row[6],row[10]),('1788','1770'))
        self.assertEqual((row[11],row[15]),('1129','1129'))

    def test_time_weighted_pwm(self):
        import numpy as np
        from x6pro_pwm import window_stats
        # F and S each rise 10 us, 3 ticks apart. Raw peaks agree.
        ft,st = np.array([0,2,10]),np.array([0,5,10])
        p=np.array([1500,1510,1510])
        r=window_stats(ft,p,st,p,0,10,0,'C1',1500)
        self.assertEqual((r['mae'],r['bias'],r['max_diff']),(3,-3,-10))
        self.assertEqual(r['f_max'],r['s_max'])
        self.assertAlmostEqual(r['rmse'],math.sqrt(30))
        with self.assertRaises(ValueError):
            window_stats(ft,p,st,p,-1,10,0,'C1',1500)

    def test_turn_reversal_timestamp(self):
        from x6pro_report import EV, first_negative_ms
        self.assertAlmostEqual(first_negative_ms([EV-.018335,EV+.021665,EV+.061665],
                                                 [15.55,15.55,-9.08]),61.665)
        with self.assertRaises(ValueError):
            first_negative_ms([EV-.02,EV,EV+.04,EV+.08],[1,-1,1,-1])
        with self.assertRaises(ValueError):
            first_negative_ms([EV-.02,EV,EV+.04],[1,1,1])

    def test_servo_endpoints(self):
        for c in range(1,6):
            flip=c in (1,2,5)
            for key,idx in [('MIN',0),('MAX',2)]:
                self.assertEqual(plant_pwm(PARAMS,CAL,c,PARAMS[f'SERVO{c}_{key}']),
                                 CAL[c-1][2-idx if flip else idx])

    def test_profile(self):
        self.assertEqual(PARAMS['INS_GYRO_FILTER'],20)
        self.assertEqual(PARAMS['SCHED_LOOP_RATE'],50)
        self.assertFalse(any(k.startswith('SIM_') for k in PARAMS))
        if not (ROOT/'data/flightlog_parsed/flight_PARM.csv').exists():
            self.skipTest('Original log export not installed')
        windows=json.loads((ROOT/'data/flightlog_replay/replay_windows.json').read_text(encoding='utf-8-sig'))
        for name in ('turn','cruise'):
            vals=read_effective(ROOT/'data/flightlog_parsed',windows[name])
            self.assertEqual(PARAMS.keys(),vals.keys())
            for k,v in vals.items():
                self.assertTrue(math.isclose(PARAMS[k],v,rel_tol=1e-10),k)

if __name__=='__main__':
    unittest.main()
