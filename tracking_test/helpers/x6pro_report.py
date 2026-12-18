"""Compare the archived B runs, X6 Pro SITL reruns and isolated interface tests."""
import argparse, json, math, struct
from pathlib import Path
import numpy as np
import pandas as pd
from scipy.signal import butter, sosfilt
from x6pro_link import NativeLink, SERVO
from x6pro_pwm import turn_pwm
from x6pro_parameters import ROOT,read_effective

R=ROOT/'results'
F=ROOT/'data'
OLD=R/'flightlog_replay_20261116_222121'
EV=1517.770335
WINDOWS={'turn':(1503,1513,1530),'cruise':(1460,1470,1510)}
read_json=lambda p:json.loads(p.read_text(encoding='utf-8-sig'))
def rms(x):return float(np.sqrt(np.mean(np.square(x))))

class JsonClock:
    """Reproduce SIM_JSON.cpp time_now_us += deltat*1.0e6, with integer truncation.

    Keep full round-trip float precision of each actual outer timestamp. Never
    estimate a time shift from a peak, correlation or aircraft state.
    """
    def __init__(self,run,rate):
        endpoints=pd.read_csv(run/'tracking_command_trace.csv',float_precision='round_trip').json_time_s
        n=rate//50
        us=[0]
        prev=0.
        for end in endpoints:
            for j in range(1,n+1):
                t=round(end-(n-j)*.02/n,9) if j<n else end
                us.append(int(us[-1]+(t-prev)*1.e6))
                prev=t
        self.us=np.array(us,dtype=np.int64)
        self.rate=rate
        self.loss_us=int((len(us)-1)*(1000000//rate)-us[-1])
        if not np.all(np.diff(self.us)>0):
            raise ValueError("Non-monotonic firmware clock")

    def __call__(self,times):
        query=np.rint(np.asarray(times)*1e6).astype(np.int64)
        frames=np.searchsorted(self.us,query)
        if np.any(frames>=len(self.us)) or not np.array_equal(self.us[frames],query):
            raise ValueError("DataFlash timestamp is not on the reconstructed JSON clock")
        return frames/self.rate

def read_imu(file,limit=-1):
    # Decode only the gyro fields. Follow FMT lengths instead of matching payload bytes.
    with file.open('rb') as h:raw=h.read(limit)
    lengths={128:89}
    offset=0
    imu_id=None
    rows=[]
    while offset+3<=len(raw):
        if raw[offset:offset+2]!=b'\xa3\x95':
            if not raw[offset:].strip(b'\xff\x00'):break
            raise ValueError(f'Bad DataFlash frame at {offset}')
        typ=raw[offset+2]
        length=lengths[typ]
        if length<3:raise ValueError('Bad record length')
        if offset+length>len(raw):break
        if typ==128:
            idx,size,name,fmt,cols=struct.unpack_from('<BB4s16s64s',raw,offset+3)
            lengths[idx]=size
            if name.rstrip(b'\0')==b'IMU':
                if not fmt.startswith(b'QBffffffIIfBBHH') or not cols.startswith(b'TimeUS,I,GyrX,GyrY,GyrZ,') or not cols.rstrip(b'\0').endswith(b'GH,AH,GHz,AHz'):
                    raise ValueError('Unexpected IMU layout')
                imu_id=idx
        elif typ==imu_id:
            t,inst,x,y,z,*_,gh,ah,grate,arate=struct.unpack_from('<QBffffffIIfBBHH',raw,offset+3)
            if inst==0 and gh:rows.append([t/1e6,x,y,z,grate])
        offset+=length
    result=np.array(rows)
    result[:,1:4]=np.rad2deg(result[:,1:4])
    if not (np.diff(result[:,0])>0).all():raise ValueError('IMU clock')
    return result

def series(t,y,start,end):
    x=np.column_stack((t,y))
    a=x[(x[:,0]>=start-.08)&(x[:,0]<=end+.08)]
    if not len(a) or not np.isfinite(a).all():raise ValueError('Empty or invalid time series')
    return a.round(7).tolist()

def first_negative_ms(t,values):
    """Time of the first recorded sign change around the selected turn reversal."""
    t,values=np.asarray(t),np.asarray(values)
    k=np.flatnonzero((t[1:]>=EV-1e-7)&(t[1:]<=EV+.3)&
                     (values[:-1]>0)&(values[1:]<0))
    if len(k)!=1:
        raise ValueError('Ambiguous turn reversal in command trace')
    return float((t[k[0]+1]-EV)*1000)

def iso(data,params,config):
    # Exercise the very same JSON interpolation, native frame number checks and PWM path.
    # The returned servo packets are a deterministic test fixture, NOT from ArduPilot.
    class Sink:
        def writerow(self,row):pass
    link=NativeLink(dict(step_s=.02,plant_servo_map=config,native_rate_hz=1000),params,Sink())
    pwm=[1530,1350,900,1550,1470]+[1500]*11
    def ack(k):return link.reply(SERVO.pack(18458,1000,k,*pwm))
    outer,sub=ack(0)
    fine=[]
    for i,row in enumerate(data.itertuples(index=False)):
        q={'timestamp':row.json_timestamp_s,'imu':{'gyro':[row.gyro_x_rad_s,row.gyro_y_rad_s,row.gyro_z_rad_s],
          'accel_body':[row.accel_x_m_s2,row.accel_y_m_s2,row.accel_z_m_s2]},
          'position':[row.position_n_m,row.position_e_m,row.position_d_m],
          'velocity':[row.velocity_n_m_s,row.velocity_e_m_s,row.velocity_d_m_s],
          'velocity_wind':[row.wind_n_m_s,row.wind_e_m_s,row.wind_d_m_s],
          'attitude':[row.roll_rad,row.pitch_rad,row.yaw_rad],'airspeed':row.airspeed_m_s,'rc':{}}
        r,p,y=np.array(q['attitude'])/2
        cr,cp,cy=np.cos([r,p,y]);sr,sp,sy=np.sin([r,p,y])
        q['quaternion']=[cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy]
        sub=link.submit(json.dumps(q))
        for j in range(20):
            fine.append(json.loads(sub)['imu']['gyro'])
            outer,sub=ack(20*i+j+1)
        if sub or SERVO.unpack(outer)[2]!=i+1:raise ValueError('Outer clock mismatch')
    raw=np.degrees(np.array(fine))
    filt=butter(2,20,fs=1000,output='sos')
    x=raw[19::20]
    return x,sosfilt(filt,x,axis=0),sosfilt(filt,raw,axis=0)[19::20],len(raw)

def native_run(run,win,out,params,tag):
    import compare_flight_replay as replay
    rec=read_json(run/'run_record.json')
    if rec['status']!='complete' or not rec['critical_parameter_readback_pass']:
        raise ValueError('No verified run: '+str(run))
    if tag!='B':
        rate={'X':1000,'C':50}[tag]
        for source in ('parameter_readback.csv','internal_PARM.csv'):
            rd=pd.read_csv(run/source).groupby('Name').Value.last().to_dict()
            bad=[n for n,v in {**params,'SIM_RATE_HZ':rate}.items() if not math.isclose(rd.get(n,math.nan),v,abs_tol=1e-6,rel_tol=1e-6)]
            if bad:raise ValueError(f'Failed controller/clock readback in {source}: '+','.join(bad))
        p=pd.read_csv(run/'parameter_snapshot.param',names=['name','value'],comment='#')
        leak=set(p.name[p.name.str.startswith('SIM_')])-{'SIM_RATE_HZ','SIM_WIND_SPD','SIM_WIND_TURB'}
        if leak:raise ValueError('Unexpected SIM overrides: '+str(leak))
        link=pd.read_csv(run/'native_link.csv').drop_duplicates('model_frame',keep='last')
        if not np.all(np.diff(link.native_frame)==rate//50) or not np.all(np.diff(link.model_frame)==1):
            raise ValueError('Native clock discontinuity')
        if not (link.loc[link.model_frame>0,'native_rate_field']==rate).all():
            raise ValueError('Unexpected native rate after startup')
    clock=JsonClock(run,int(rec.get('native_rate_hz',50)))
    result=replay.compare_one(run,ROOT,out,clock_mapper=clock)
    pair=result['pairs']
    if not (pair.sim_att_valid & pair.sim_truth_valid).all():raise ValueError('Partial replay')
    o,a,b=WINDOWS[win]
    offset=o-rec['actual_warmup_s']
    raw=pd.read_csv(run/'feedback_trace.csv')
    if tag!='B' and (link.model_frame.iloc[-1]!=len(raw) or
                     link.native_frame.iloc[-1]-link.native_frame.iloc[0]!=len(raw)*(rate//50)):
        raise ValueError('Missing terminal firmware frame')
    t=raw.sim_time_s.to_numpy()+offset
    x=np.degrees(raw[['gyro_x_rad_s','gyro_y_rad_s','gyro_z_rad_s']].to_numpy())
    plant=pd.read_csv(run/'trace.csv')
    if len(plant)!=len(raw) or not np.allclose(plant.model_time_s,raw.sim_time_s,rtol=0,atol=1e-7):
        raise ValueError('Plant and JSON timestamps do not match')
    dx=np.abs(plant[['roll_rate_deg_s','pitch_rate_deg_s','yaw_rate_deg_s']].to_numpy()-x)
    if not np.isfinite(dx).all() or dx.max()>1e-5:
        raise ValueError('Body rates changed before the SITL interface')
    imu=read_imu(run/'logs/00000001.BIN')
    ti=clock(imu[:,0])+offset-.02
    g=imu[:,1:4]
    sel=(ti>=a)&(ti<=b)
    if ti[sel].min()>a+.1 or ti[sel].max()<b-.1 or np.max(np.diff(ti[sel]))>.081:
        raise ValueError('Missing IMU coverage')
    def log(code,field):
        d=pd.read_csv(run/f'internal_{code}.csv')
        return series(clock(d.TimeUS/1e6)+offset-.02,d[field],a,b)
    s={'roll':log('ATT','Roll'),'pitch':log('ATT','Pitch'),'cmd':log('ATT','DesRoll'),
       'act':log('PIDR','Act'),'tar':log('PIDR','Tar'),
       'err':series(pair.flight_TimeUS/1e6,pair.sim_estimate_minus_flight_estimate_roll_deg,a,b)}
    stats={'window':win,'case':tag,'rows':len(pair),'path':run.name,
           'imu0_GHz_median':float(np.median(imu[sel,4])),
           'native_hz':int(rec.get('native_rate_hz',50)),
           'firmware_clock_loss_us':clock.loss_us,
           'gyro_cutoff_hz':int(rec.get('gyro_filter_hz',20)),
           'command_target_err_max':float(pair.flight_target_minus_sim_target_roll_deg.abs().max()),
           'roll_rmse':rms(pair.sim_estimate_minus_flight_estimate_roll_deg),
           'pitch_rmse':rms(pair.sim_estimate_minus_flight_estimate_pitch_deg),
           'roll_cmd_rmse':rms(pair.flight_target_minus_sim_target_roll_deg)}
    # Independent replication. Use each run's own input without changing its
    # amplitude, time or phase. Omit the mean sensor offset only in this diagnostic.
    fine=np.arange(1,len(clock.us))/clock.rate-.02+offset
    pred=sosfilt(butter(2,20,fs=1000,output='sos'),np.interp(fine,t,x[:,0]))
    residual=g[sel,0]-np.interp(ti[sel],fine,pred)
    stats['filter_residual_std']=float(residual.std())
    stats['filter_mean_bias']=float(residual.mean())
    stats['max_plant_json_rate_error']=float(dx.max())
    if clock.rate==50:
        # Falsification check. Same data and update count, different coefficients.
        pred50=sosfilt(butter(2,20,fs=50,output='sos'),np.interp(fine,t,x[:,0]))
        stats['filter_residual_std_fs50']=float((g[sel,0]-np.interp(ti[sel],fine,pred50)).std())
    stats['imu_samples']=int(sel.sum())
    stats['native_frames']=len(clock.us)-1
    stats['model_frames']=len(raw)
    stats['dropped']=int(rec['packet_dropped'])
    stats['invalid']=int(rec['packet_invalid'])
    stats['duplicates']=int(rec['packet_duplicate'])
    if tag!='B':
        cleanup=read_json(run/'tracking_cleanup.json')
        stats['forced_cleanup']=bool(cleanup['forced_after_timeout'])
    for j,c in enumerate('pqr'):
        s[c]=series(t,x[:,j],a,b)
        s['imu'+c]=series(ti,g[:,j],a,b)
        stats[c+'_imu_vs_sent_rmse']=rms(g[sel,j]-np.interp(ti[sel],t,x[:,j]))
    if win=='turn':
        cmd=pd.read_csv(run/'tracking_command_trace.csv')
        stats['request_negative_ms']=first_negative_ms(cmd.model_time_s+offset,cmd.request_roll_deg)
        stats['target_negative_ms']=first_negative_ms(*np.asarray(s['cmd']).T)
        for key in ['p','imup','act','roll']:
            arr=np.array(s[key]);z=arr[(arr[:,0]>=EV)&(arr[:,0]<=EV+3)]
            tt,v=z[z[:,1].argmin()]
            stats[key+'_min']=v;stats[key+'_min_time']=tt-EV
        stats['peak_dt_ms']=1000*(stats['imup_min_time']-stats['p_min_time'])
        stats['uncorrected_peak_dt_ms']=1000*(imu[np.argmin(abs(ti-(EV+stats['imup_min_time']))),0]+offset-.02-EV-stats['p_min_time'])
        stats['roll_3s_rmse']=rms(pair.loc[pair.flight_TimeUS.between(EV*1e6,(EV+3)*1e6),'sim_estimate_minus_flight_estimate_roll_deg'])
    return s,stats,raw,ti,g,t

def imu_metrics(stats, w, flight, ti, imu):
    """Sample simulation on the original flight IMU timestamps, without shifting peaks."""
    _,start,stop=WINDOWS[w]
    valid=(flight[:,0]>=start)&(flight[:,0]<=stop)
    ft=flight[valid,0]
    if min(ft)<ti[0] or max(ft)>ti[-1] or np.max(np.diff(ft))>.081:
        raise ValueError('Insufficient comparison data')
    stats['flight_imu0_GHz_median']=float(np.median(flight[valid,4]))
    err=np.interp(ft,ti,imu[:,0])-flight[valid,1]
    stats['imup_vs_flight_rmse']=rms(err)
    if w=='turn':
        mask=(ft>=EV)&(ft<=EV+3)
        stats['imup_vs_flight_3s_rmse']=rms(err[mask])
        stats['flight_imup_min']=float(flight[valid,1][mask].min())
        stats['flight_imup_min_time']=float(ft[mask][flight[valid,1][mask].argmin()]-EV)
        stats['p_peak_ratio']=abs(stats['imup_min']/stats['p_min'])


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--campaign',type=Path)
    args=parser.parse_args()
    out=args.campaign.resolve() if args.campaign else R/'X6Pro_interface_check'
    out.mkdir(exist_ok=True)
    paths={}
    if args.campaign:
        for path in (out/'runs.txt').read_text(encoding='utf-8-sig').splitlines():
            if not path.strip():continue
            from x6pro_tau import run_path
            run=run_path(out,path)
            cfg=read_json(run/'config.json')
            k={'x6pro_native':'X','x6pro_control50':'C'}[cfg['profile']]
            paths[cfg['replay']['output_label'],k]=run
        if ('turn','X') in paths and ('turn','C') in paths:
            reference,control=(paths['turn',k] for k in ('X','C'))
            if (reference/'command_schedule.csv').read_bytes()!=(control/'command_schedule.csv').read_bytes():
                raise ValueError('Inconsistent turn commands')
            def shared_settings(path):
                settings=read_json(path/'link_config.json')
                settings.pop('native_rate_hz')
                snapshot=(path/'parameter_snapshot.param').read_text(encoding='utf-8-sig')
                fw=read_json(path/'run_record.json')['sitl']
                return fw['commit'],fw['binary_sha256'],settings,[row for row in snapshot.splitlines() if not row.startswith('SIM_RATE_HZ,')]
            if shared_settings(reference)!=shared_settings(control):
                raise ValueError('Unexpected changes between the two X6 Pro turn configurations')
    mani=read_json(F/'flightlog_replay/replay_windows.json')
    params=read_effective(F/'flightlog_parsed',mani['turn'])
    if params!=read_effective(F/'flightlog_parsed',mani['cruise']):raise ValueError('Parameter mismatch')
    baseline=(OLD/'replay_runs.txt').read_text(encoding='utf-8-sig').splitlines()
    flight=read_imu(F/'00000015.BIN',11000000)
    fp=pd.read_csv(F/'flightlog_parsed/flight_PIDR.csv',nrows=15000)
    metrics=[];checks=[];datasets={};pwm=None
    audit=pd.DataFrame({'flight':pd.Series(params)}).sort_index()
    for w,(origin,start,stop) in WINDOWS.items():
        att=pd.read_csv(F/f'flightlog_replay/flight_replay_{w}_ATT.csv')
        if w=='turn' and abs(first_negative_ms(att.TimeUS/1e6,att.DesRoll))>.001:
            raise ValueError('Turn origin must be the first negative ATT.DesRoll record')
        signals={k:series(att.TimeUS/1e6,att[c],start,stop) for k,c in [('roll','Roll'),('pitch','Pitch'),('cmd','DesRoll')]}
        for k,c in [('act','Act'),('tar','Tar')]:signals[k]=series(fp.TimeUS/1e6,fp[c],start,stop)
        for j,c in enumerate('pqr'):signals['imu'+c]=series(flight[:,0],flight[:,j+1],start,stop)
        ds={'F':signals}
        for k in ['B','C','X']:
            if k=='B':run=R/next(n for n in baseline if 'Replay_'+w+'_flightlog_matched' in n)
            elif (w,k) in paths:run=paths[w,k]
            else:continue
            print('Checking',run.name,flush=True)
            ds[k],stats,raw,ti,imu,t=native_run(run,w,out,params,k)
            if w=='turn' and k=='X':
                rec=read_json(run/'run_record.json')
                pwm=turn_pwm(F,run,out,JsonClock(run,rec['native_rate_hz']),
                             origin-rec['actual_warmup_s'],(start,stop),EV,params)
            audit[w+'_'+k]=pd.read_csv(run/'parameter_readback.csv').groupby('Name').Value.last()
            imu_metrics(stats,w,flight,ti,imu)
            metrics.append(stats)
            if k!='B':continue
            cal=pd.read_csv(run/'project_defaults.csv').set_index('Name').Value
            cfg=[[cal[f'SERVO{i}_{f}'] for f in ['MIN','TRIM','MAX','REVERSED']] for i in range(1,6)]
            x,y,z,count=iso(raw,params,cfg)
            ds['test']={}
            sel=(ti>=start)&(ti<=stop)
            idx=np.rint((ti[sel]-t[0])*50).astype(int)
            if abs(t[idx]-ti[sel]).max()>.001:raise ValueError('Unexpected archived clock')
            for j,c in enumerate('pqr'):
                ds['test']['slow'+c]=series(t,y[:,j],start,stop)
                ds['test']['fast'+c]=series(t,z[:,j],start,stop)
                err=y[idx,j]-imu[sel,j]
                evidence=dict(window=w,axis=c,frames=len(t),subframes=count,
                    centered_rmse_vs_old=float(err.std()),bias_old_minus_filter=-float(err.mean()),
                    old_vs_truth=rms(y[idx,j]-x[idx,j]),new_vs_truth=rms(z[idx,j]-x[idx,j]))
                if w=='turn' and j==0:
                    event=(t>=EV)&(t<=EV+3)
                    for nm,sig in [('plant',x),('slow',y),('fast',z)]:
                        q=sig[event,j].argmin()
                        evidence[nm+'_min']=sig[event,j][q]
                        evidence[nm+'_time']=t[event][q]-EV
                checks.append(evidence)
        datasets[w]=ds
    pd.DataFrame(metrics).to_csv(out/'closed_loop.csv',index=False,encoding='utf-8-sig')
    pd.DataFrame(checks).to_csv(out/'interface.csv',index=False,encoding='utf-8-sig')
    audit['old_diff']=~np.isclose(audit.flight,audit.turn_B,atol=1e-6,rtol=1e-6)
    audit.index.name='Name'
    audit.to_csv(out/'controller_readback.csv',encoding='utf-8-sig')
    data={'metrics':metrics,'checks':checks,'series':datasets,'pwm':pwm,'parameter_count':len(params),
          'audit':json.loads(audit.reset_index().to_json(orient='records',double_precision=12))}
    if (out/'tau_runs.txt').is_file():
        from x6pro_tau import sweep
        ref_stats=next(m for m in metrics if m['window']=='turn' and m['case']=='X')
        data['tau']=sweep(out,paths['turn','X'],datasets['turn'],ref_stats,params,
                          EV,WINDOWS['turn'],native_run,imu_metrics,flight)
    text=Path(__file__).with_name('x6pro_layout.html.in').read_text(encoding='utf-8')
    html=text.replace('@@DATA@@',json.dumps(data,allow_nan=False,separators=(',',':')))
    file=out/'x6pro_comparison.html'
    tmp=file.with_suffix('.html.tmp')
    tmp.write_text(html,encoding='utf-8')
    tmp.replace(file)
    print(file)
if __name__=='__main__':main()
