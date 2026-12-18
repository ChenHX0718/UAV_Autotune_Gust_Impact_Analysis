"""Generate the flight controller profile from the effective DataFlash PARM values.
No device IDs, board orientation, bus/serial pins or IMU offsets are transplanted."""
from pathlib import Path
import csv
import re
import math
import hashlib
import json

ROOT=Path(__file__).resolve().parents[1]
GROUPS=('RLL_', 'RLL2SRV_', 'PTCH_', 'PTCH2SRV_', 'YAW_', 'YAW2SRV_', 'KFF_',
        'TECS_','NAVL1_','SCALING_','AIRSPEED_','ROLL_','STAB_','STALL_','MIXING_',
        'DSPOIL','ACRO_','FBWB_','FLAP_','TRIM_','FWD_BAT_','STEER2SRV_','RUDD',
        'THR_', 'THROTTLE_', 'RCMAP_', 'AUTOTUNE_', 'INS_HNT')
EXACT={'INS_GYRO_FILTER','INS_ACCEL_FILTER','INS_GYRO_RATE','INS_FAST_SAMPLE','SCHED_LOOP_RATE',
       'SERVO_AUTO_TRIM','SERVO_RATE','FLIGHT_OPTIONS','LEVEL_ROLL_LIMIT','STICK_MIXING',
       'ARSPD_USE','USE_REV_THRUST','AHRS_EKF_TYPE','EK3_PRIMARY','EK3_IMU_MASK'}
def selected(k):
    return (k in EXACT or k.startswith(GROUPS) or
            bool(re.fullmatch(r'(SERVO[1-5]|RC[1-4])_(FUNCTION|MIN|MAX|REVERSED|TRIM|DZ)',k)))

def read_effective(parsed,ref):
    a,b=ref['flight_replay_origin_time_us'],ref['flight_end_time_us']
    vals={}
    with (parsed/'flight_PARM.csv').open(encoding='utf-8-sig') as h:
        for r in csv.DictReader(h):
            name=r['Name'].strip()
            if not selected(name):continue
            time=int(r['TimeUS'])
            if time>b:continue
            v=float(r['Value'])
            if not math.isfinite(v):raise ValueError(name)
            if time>a and vals.get(name)!=v:
                raise ValueError(f'Control parameter changed during segment: {name}')
            vals[name]=v
    for k,v in {'INS_GYRO_FILTER':20,'SCHED_LOOP_RATE':50,'PTCH_TRIM_DEG':0,'KFF_THR2PTCH':0,
                'SERVO1_FUNCTION':4,'SERVO2_FUNCTION':19,'SERVO3_FUNCTION':70,
                'SERVO4_FUNCTION':21,'SERVO5_FUNCTION':4,'YAW_RATE_ENABLE':0,
                'RCMAP_ROLL':1,'RCMAP_PITCH':2,'RCMAP_THROTTLE':3,'RCMAP_YAW':4}.items():
        if vals.get(k)!=v:raise ValueError(f'Unexpected control layout or rate: {k}')
    return vals

def main():
    manifest=json.loads((ROOT/'data/flightlog_replay/replay_windows.json').read_text(encoding='utf-8-sig'))
    parsed=ROOT/'data/flightlog_parsed'
    profiles=[read_effective(parsed,manifest[n]) for n in ('turn','cruise')]
    if profiles[0]!=profiles[1]:raise ValueError('Separate segment profiles required')
    with (parsed/'flight_VER.csv').open(encoding='utf-8-sig') as h:
        version=next(csv.DictReader(h))['FWS']
        if '1511f271' not in version:raise ValueError(version)
    out=ROOT/'configs/x6pro_controller.param'
    text=('# ZeroOne X6 Pro | 00000015.BIN | '+version+' | shared cruise and turn PARM\n'
          '# Controller and active output settings for simulation only, never flash this file.\n'
          +''.join(f'{k},{v:.12g}\n' for k,v in sorted(profiles[0].items())))
    out.write_text(text,encoding='utf-8')
    print(out.name,len(profiles[0]),'parameters',hashlib.sha256(out.read_bytes()).hexdigest())
if __name__=='__main__':main()
