"""Compare the two aileron output channels before any plant calibration."""
import struct
import numpy as np
import pandas as pd


CHANNELS = ('C1', 'C5')


def check_coverage(t, pwm, start, end, max_gap):
    if len(t) < 2 or t[0] > start or t[-1] < end or np.any(np.diff(t) <= 0):
        raise ValueError('Missing or unordered aileron timestamps')
    if np.diff(t).max() > max_gap or not np.all((pwm > 0) & (pwm < 3000)):
        raise ValueError('Gap or invalid PWM in turn')


def held_comparison(ft, fp, st, sp, a, b):
    """Exact union of time boundaries, in microseconds. Never pick future samples."""
    if a >= b or min(a-ft[0],a-st[0],ft[-1]-b,st[-1]-b) < 0:
        raise ValueError('PWM window is not covered')
    cuts = np.unique(np.r_[a, ft[(ft>a)&(ft<b)], st[(st>a)&(st<b)], b])
    left = cuts[:-1]
    fi = np.searchsorted(ft, left, side='right')-1
    si = np.searchsorted(st, left, side='right')-1
    f, s = fp[fi], sp[si]
    return left, np.diff(cuts), ft[fi], st[si], f, s, s-f


def window_stats(ft, fp, st, sp, a, b, event, channel, trim):
    t, dt, _, _, f, s, error = held_comparison(ft, fp, st, sp, a, b)
    k = int(np.argmax(abs(error)))
    avg = lambda v: float(np.average(v, weights=dt))
    row = dict(trim=int(trim), channel=channel, bias=avg(error), mae=avg(abs(error)),
               rmse=avg(error**2)**.5, max_abs=int(abs(error[k])), max_diff=int(error[k]),
               max_at_ms=float(t[k]-event)/1000, max_f=int(f[k]), max_s=int(s[k]))
    for prefix, times, pwm in [('f',ft,fp),('s',st,sp)]:
        mask = (times>=a)&(times<b)
        v = pwm[mask]
        row[prefix+'_n'] = len(v)
        row[prefix+'_min'] = int(v.min())
        row[prefix+'_max'] = int(v.max())
        row[prefix+'_peak_ms'] = float(times[mask][v.argmax()]-event)/1000
        row[prefix+'_span'] = int(np.ptp(v))
    return row


def turn_pwm(data, run, out, clock, offset, window, reversal, params):
    a,b,ev = (round(v*1e6) for v in (*window,reversal))
    # Check flight channels and time directly against the original BIN at export offsets.
    file = data/'flightlog_parsed'/'flight_RCOU.csv'
    parts = []
    for part in pd.read_csv(file, usecols=['ByteOffset','TimeUS',*CHANNELS], chunksize=8192):
        parts.append(part[part.TimeUS.between(a-100000,b+100000)])
        if part.TimeUS.iloc[-1] > b+100000:
            break
    flight = pd.concat(parts)
    with (data/'00000015.BIN').open('rb') as raw:
        for r in flight.itertuples(index=False):
            raw.seek(r.ByteOffset)
            magic,ts,c1,c5 = struct.unpack('<3sQH6xH',raw.read(21))
            if (magic,ts,c1,c5) != (b'\xa3\x95\x3e',r.TimeUS,r.C1,r.C5):
                raise ValueError('Flight RCOU export differs from 00000015.BIN')
    ft = flight.TimeUS.to_numpy(dtype=np.int64)
    fp = flight[list(CHANNELS)].to_numpy(dtype=np.int64)
    check_coverage(ft, fp, a, b, 60000)
    # SITL DataFlash timestamps use the same clock reconstruction as IMU and ATT.
    # native_link C1/C5 are captured before plant_pwm. Never use plant_C1/plant_C5.
    logged = pd.read_csv(run/'internal_RCOU.csv')
    native = pd.read_csv(run/'native_link.csv',usecols=['model_frame','json_timestamp_s',*CHANNELS])
    native = native.drop_duplicates('model_frame',keep='last')
    def trimmed(frame, sec, gap):
        t = np.rint(sec*1e6).astype(np.int64)+round(offset*1e6)-20000
        mask = (t>=a-100000)&(t<=b+100000)
        p = frame[list(CHANNELS)].to_numpy(dtype=np.int64)[mask]
        check_coverage(t[mask],p,a,b,gap)
        return t[mask],p
    rt,rp = trimmed(logged,clock(logged.TimeUS/1e6),60000)
    nt,npwm = trimmed(native,native.json_timestamp_s.to_numpy(),20000)
    m = (rt>=a)&(rt<b)
    j = np.searchsorted(nt,rt[m])
    matched = ((npwm[j]==rp[m]).all(axis=1)) & ((nt[j]-rt[m])<=20000)
    results = {'matched':int(matched.sum()),'checked':int(m.sum()),'sources':{}}
    rows,intervals = [], []
    for source,st,sp in [('rcou',rt,rp),('native',nt,npwm)]:
        result = {'turn':[], 'focus':[], 'detail':[], 'curves':{}}
        results['sources'][source] = result
        t,dt,tf,ts,f,s,d = held_comparison(ft,fp,st,sp,a,b)
        # Split export rows at subwindow boundaries for exact weighted recomputation.
        boundaries = np.unique(np.r_[t, ev, ev+400000, ev+3000000, b])
        ii = np.searchsorted(t, boundaries[:-1], side='right')-1
        detail = pd.DataFrame(dict(source=source,start_us=boundaries[:-1],
            from_reversal_us=boundaries[:-1]-ev,duration_us=np.diff(boundaries),
            flight_record_us=tf[ii],sim_record_on_flight_clock_us=ts[ii]))
        for n,c in enumerate(CHANNELS):
            trim = params['SERVO'+c[1]+'_TRIM']
            for key,lo,hi in [('turn',a,b),('focus',ev,ev+3000000),('detail',ev,ev+400000)]:
                row = window_stats(ft,fp[:,n],st,sp[:,n],lo,hi,ev,c,trim)
                result[key].append(row)
                rows.append(dict(source=source,window=key,start_us=lo,end_us=hi,**row))
            result['curves'][c] = {
                'f':np.column_stack((ft/1e6,fp[:,n])).tolist(),
                's':np.column_stack((st/1e6,sp[:,n])).tolist(),
                'err':np.column_stack((np.r_[t,b]/1e6,np.r_[d[:,n],d[-1,n]])).tolist()}
            for name,v in [('flight',f),('sim_raw',s),('sim_minus_flight',d)]:
                detail[name+'_'+c+'_us'] = v[ii,n]
        intervals.append(detail)
    pd.DataFrame(rows).to_csv(out/'turn_pwm_summary.csv',index=False,encoding='utf-8-sig')
    pd.concat(intervals).to_csv(out/'turn_pwm_intervals.csv',index=False,encoding='utf-8-sig')
    return results
