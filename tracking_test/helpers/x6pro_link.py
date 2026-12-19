"""X6 Pro replay only. Two lockstep clocks, without modifying ArduPlane."""
import json
import math
import struct

SERVO = struct.Struct("<HHI16H")
# Calibration at the Simulink plant boundary, in native ArduPlane channel order.
# The pilot/flight calibration remains untouched on the firmware side.
def plant_pwm(p, cfg, index, pwm):
    prefix = f"SERVO{index}_"
    lo, mid, hi, rev = (p[prefix+n] for n in ("MIN","TRIM","MAX","REVERSED"))
    pmin, neutral, pmax, reverse = cfg[index-1]
    if not (lo < hi and pmin < pmax):
        raise ValueError("Bad PWM range")
    if index == 3:
        x = min(1.,max(0.,(pwm-lo)/(hi-lo)))
        return round(pmin+(pmax-pmin)*(1-x if bool(rev)!=bool(reverse) else x))
    if not lo < mid < hi or not pmin < neutral < pmax:
        raise ValueError("Invalid trim")
    x = (pwm-mid)/(hi-mid if pwm>=mid else mid-lo)
    if bool(rev)!=bool(reverse):
        x = -x
    return round(neutral+max(-1.,min(x,1.))*(pmax-neutral if x>=0 else neutral-pmin))

def mix_vec(a,b,w):
    return [x+(y-x)*w for x,y in zip(a,b)]

def interpolate_frame(a,b,j,n):
    """Linear interpolation over the completed plant interval only. Hold RC until the endpoint."""
    if j == n:
        return b
    w = j/n
    f = a.copy()
    f['timestamp'] = round(b['timestamp']-(n-j)*.02/n,9)
    for k in ('position','velocity','velocity_wind'):
        f[k] = mix_vec(a[k],b[k],w)
    f['airspeed'] = a['airspeed']+(b['airspeed']-a['airspeed'])*w
    f['imu'] = {k:mix_vec(a['imu'][k],b['imu'][k],w) for k in ('gyro','accel_body')}
    f['attitude'] = [x+w*math.remainder(y-x,2*math.pi) for x,y in zip(a['attitude'],b['attitude'])]
    qa,qb = a['quaternion'],b['quaternion']
    if sum(x*y for x,y in zip(qa,qb)) < 0:
        qb = [-x for x in qb]
    q = mix_vec(qa,qb,w)
    length = math.sqrt(sum(x*x for x in q))
    f['quaternion'] = [x/length for x in q]
    return f

class NativeLink:
    """One MATLAB exchange per 20 ms, one native servo handshake per SITL step."""
    def __init__(self,s,p,writer,timing_writer=None):
        self.n = int(s['native_rate_hz'])//50
        if self.n not in (1,20) or s['native_rate_hz']!=50*self.n or s['step_s']!=.02:
            raise ValueError("Expected 50 Hz plant interface and 50 or 1000 Hz native JSON")
        self.cal=s['plant_servo_map']
        self.p=p
        self.writer=writer
        self.timing_writer=timing_writer
        if timing_writer is not None:
            timing_writer.writerow(["json_timestamp_s","native_frame","substep","sent_rc1_us","C1","C5"])
        self.prev=None
        self.current=None
        self.frame=None
        self.outer=0
        self.j=0
        self.duplicates=0
        self.submitted=0
        self.last_json=None
        self.writer.writerow(['model_frame','native_frame','native_rate_field','json_timestamp_s',
                              'native_substeps','repeat_count',*[f'C{i}' for i in range(1,6)],
                              *[f'plant_C{i}' for i in range(1,6)]])
    def submit(self,data):
        if self.current is not None or self.frame is None:
            raise RuntimeError('Unexpected plant input')
        self.current=json.loads(data)
        if abs(self.current['timestamp']-(self.outer+1)*.02)>1e-6:
            raise RuntimeError('Invalid plant time')
        self.j=0
        return self.advance()
    def advance(self):
        self.j+=1
        f=interpolate_frame(self.prev or self.current,self.current,self.j,self.n)
        self.submitted+=1
        if self.timing_writer is not None:
            self.sent_rc1=f["rc"]["rc_1"]
        if abs(f['timestamp']-self.submitted/(50*self.n))>1e-6:
            raise RuntimeError('Native JSON timestamp mismatch')
        self.last_json=(b'\n' if self.submitted==1 else b'')+json.dumps(
            f,separators=(',',':'),allow_nan=False).encode()+b'\n'
        return self.last_json
    def reply(self,packet):
        # Returns (send to Simulink, send to firmware). Do not advance on duplicate frame IDs.
        magic,rate,num,*pwm=SERVO.unpack(packet)
        if magic!=18458:
            raise ValueError('Invalid native JSON packet')
        if self.frame is not None:
            if num==self.frame:
                self.duplicates+=1
                if self.current is not None:
                    return None,self.last_json
                if self.outer:
                    return None,None
            elif num!=(self.frame+1)%2**32 or self.current is None:
                raise RuntimeError(f'Native frame mismatch {self.frame} -> {num}')
            else:
                self.frame=num
                if self.timing_writer is not None:
                    self.timing_writer.writerow([self.submitted/(50*self.n),num,self.j,self.sent_rc1,pwm[0],pwm[4]])
                if self.j<self.n:
                    return None,self.advance()
                self.prev,self.current=self.current,None
                self.outer+=1
        self.frame=num
        raw=pwm[:5]
        # Until the first real servo sample, zero is a sentinel, not full deflection.
        pwm[:5]=[plant_pwm(self.p,self.cal,i,v) if v else round(self.cal[i-1][1])
                 for i,v in enumerate(raw,1)]
        self.writer.writerow([self.outer,num,rate,self.submitted/(50*self.n),self.j,
                              self.duplicates,*raw,*pwm[:5]])
        return SERVO.pack(magic,50,self.outer,*pwm),None
