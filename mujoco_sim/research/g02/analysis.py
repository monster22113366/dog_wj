from common import *
from phase import angle,tilt
from decompose import decomposition

def first(d,mask):
    ids=np.flatnonzero(mask)
    return None if not len(ids) else int(ids[0]*2000)

def summarize(folder,tag,aid):
    d=read(folder/'ticks0.csv.gz',True)
    cfg=json.loads((folder/'config.json').read_text())
    n=len(d['tick'])
    assert np.array_equal(d['tick'],np.arange(n))
    q=vec(d,'quat','0123');est=vec(d,'est','0123')
    err=angle(q,est)
    vel=norm(vec(d,'vel_')-vec(d,'est_vel_'))
    height=abs(d['height_est']-d['pos_z'])
    v=d['fr_knee_motor_dq']
    fault=first(d,d['health']==2)
    c=first(d,d['contacts']>0)
    valid=d['t']<min(.042,(c or 42000)*1e-6)
    def rms(x):return None if not np.isfinite(x).any() else np.nanmean(x*x)**.5
    win=d['t']<.174
    def point(k,i=1769):
        return None if n<=i or not np.isfinite(d[k][i]) else d[k][i]
    return dict(version=tag,A_sha=aid,case=folder.name,step=cfg['step_us'],ticks=n,
        contact_us=c,sat_us=first(d,abs(d['fr_knee_motor_sent'])>=19.999),
        precontact_knee_peak=abs(v[valid]).max(initial=0),
        attitude_error_gt5_us=first(d,err>5),support_us=first(d,d['stage']==2),
        walk_us=first(d,d['stage']==3),swing_us=first(d,(d['stage']==3)&(d['fr_phase']==1)),
        gather_us=first(d,d['stage']==4),fault_us=fault,
        fault_reason=None if fault is None else int(d['reason'][fault//2000]),
        support_ticks=sum(d['stage']==2),end_z=d['pos_z'][-1],
        true174=tilt(q)[87] if n>87 else None,est174=tilt(est)[87] if n>87 else None,
        v_rms_174=rms(vel[win]),h_rms_174=rms(height[win]),
        v_rms_valid=rms(vel),h_rms_valid=rms(height),kf_samples=np.isfinite(vel).sum(),
        rr_static3538=point('rr_static'),rr_static_ok3538=point('rr_static_ok') if n>1769 and np.isfinite(d['rr_load'][1769]) else None,
        rr_fz3538=point('rr_grf_z'),rr_slip3538=point('rr_slip') if point('rr_contact') else None,
        rr_v3538=norm(vec(d,'rr_static_velocity_used_W_')[1769]) if n>1769 and np.isfinite(d['rr_static_velocity_used_W_x'][1769]) else None)

def numerical(out):
    rows=[];feedback=[]
    for profile in PROFILES:
        ref=None
        for step in sorted(STEPS):
            f=out/f'replay_attitude_BASELINE_500_{profile}_{step}'
            a=dict(np.load(f/'trace.npz'))
            s=json.loads((f/'summary.json').read_text())
            raw=read(out/f'attitude_{profile}_{step}/ticks0.csv.gz',True)
            dt=step*1e-6
            # Consistent substep pre-state vs solve impulse. Midpoint estimates work.
            work=.5*np.sum((a['eq_vel'][1:]+a['eq_vel'][:-1])*a['eq_impulse'][:-1],axis=(1,2))
            impulse=a['eq_impulse'].reshape(-1,2000//step,4,3).sum(axis=1)
            v=a['eq_vel']
            hf=norm(v[1:]-v[:-1])
            idx=a['us']%2000==0
            torque=np.column_stack([raw[k+'_sent'] for k in AXES])
            b=dict(q=a['q_tree'][idx,:,:3],v=a['v_tree'][idx,:,:3],z=a['q'][idx,2],
                   att=a['q'][idx,3:7],impulse=impulse,acc=a['specific'][a['us']%1000==0],
                   closed_z=raw['pos_z'],closed_q=np.column_stack([raw[k+'_true'] for k in AXES]),
                   cmd=torque,closed_acc=vec(raw,'acc_'))
            if ref is None:ref=b
            def rms(x):return np.mean(x**2)**.5
            row=dict(profile=profile,step=step)
            for k in ('pos_peak_mm','speed_peak','speed_rms','grf_peak','first_in_window_us','iterations_max',
                      'iteration_limit_hits','peak_impulse','force_peak','specific_peak','passive_mismatch_rms','eq_work_J','delta_energy','motor_work_J'):
                row[k]=s[k]
            row.update(eq_midpoint_J=work.sum(),eq_positive_J=np.maximum(work,0).sum(),
                       eq_velocity_step_rms=rms(hf),peak_2ms_impulse=norm(impulse).max(),
                       att_deg_max=angle(b['att'],ref['att']).max())
            for k in ['q','v','z','acc','impulse']:row[k+'_rms_vs125']=rms(b[k]-ref[k])
            rows.append(row)
            for end in [20000,40000,100000,174000,620000]:
                selection=raw['tick']*2000<end
                feedback.append(dict(profile=profile,step=step,end_exclusive_us=end,
                    **{k:rms((b[k]-ref[k])[selection]) for k in ['q','closed_q','z','closed_z','cmd','closed_acc']}))
    table(out/'convergence.csv',rows)
    table(out/'feedback.csv',feedback)
    table(out/'physics.csv',[dict(name=f.parent.name,**{k:v for k,v in json.loads(f.read_text()).items()
        if k not in ('origin','config','eq_solimp','window')}) for f in sorted(out.glob('*/summary.json'))])
    branch=[]
    for f in sorted(out.glob('*/trace.npz')):
        if not (f.parent.name.startswith(('switch','replay_rr'))):continue
        a=dict(np.load(f))
        j=np.flatnonzero(a['us']==3538000)[0]
        branch.append(dict(name=f.parent.name,z=a['q'][j,2],fz=a['fz'][j,1],slip=a['slip'][j,1],
            tip=norm(a['tip_v'][j,1]),passive_delta=norm(a['passive_delta'][j,1]),
            eq_mm=1000*norm(a['eq_pos'][j,1]),eq_v=norm(a['eq_vel'][j,1]),
            peak_impulse_first_2ms=norm(a['eq_impulse'][:4]).max()))
    table(out/'branches.csv',branch)

def analyse(out,window):
    rows=[]
    for b in [out]+sorted((out/'candidates').glob('*/')):
        tag='G01' if b==out else b.name
        info=json.loads((b/'binding.json').read_text())
        for f in sorted(b.glob('*/config.json')):
            if tag!='G01':
                assert f.read_bytes()==(out/f.parent.name/f.name).read_bytes()
            with gzip.open(f.parent/'manifest.json.gz') as stream:
                manifest=json.load(stream)
            assert manifest['build_identity']==info['identity']
            assert manifest['exit_code']==0 and manifest['schema']==3
            assert manifest['sha256']['models/flat.xml']==info['model_sha256']
            rows.append(summarize(f.parent,tag,info['A_sha256']))
    table(out/'closed.csv',rows)
    numerical(out)
    decomposition(out,window)
    from figures import plot
    plot(out)
    summary=['# Frozen experiment report','',
        'G01 data and separately bound candidate trajectories. Fault-free windows have no motion verdict.','',
        '| Version | Scenario | First contact (µs) | First fault (µs) | Reason bits | Valid KF ticks |',
        '|---|---|---:|---:|---:|---:|']
    for r in rows:
        values=[r[k] for k in ('version','case','contact_us','fault_us','fault_reason','kf_samples')]
        summary.append('| '+' | '.join('—' if x is None else str(x) for x in values)+' |')
    for fig in sorted((out/'plots').glob('*.png')):
        summary.extend(['',f'![{fig.stem}](plots/{fig.name})'])
    (out/'report.md').write_text('\n'.join(summary)+'\n')
