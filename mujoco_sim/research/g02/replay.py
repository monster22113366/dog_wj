"""Open loop. No estimator or controller is called by this module."""
from common import *

def ground(p):
    m,d=p.m,p.d
    f=np.zeros(4); count=np.zeros(4); slip=np.full(4,np.nan)
    buf=np.empty(6)
    jac=np.empty((3,m.nv))
    for j,c in enumerate(d.contact):
        if p.floor not in c.geom or c.efc_address<0: continue
        pad=int(sum(c.geom)-p.floor)
        if pad not in p.pad: continue
        l=p.pad.index(pad)
        mj.mj_contactForce(m,d,j,buf)
        f[l]+=(c.frame.reshape(3,3).T@buf[:3])[2]*(1 if c.geom[0]==p.floor else -1)
        mj.mj_jac(m,d,jac,None,c.pos,m.geom_bodyid[pad])
        slip[l]=np.fmax(slip[l],norm((jac@d.qvel)[:2]))
        count[l]+=1
    return f,count,slip

def sample(p):
    d,m=p.d,p.m
    J=p.J(d)
    vel=d.qvel[p.v]
    j=np.empty((3,m.nv))
    tip_v=[]; passive_delta=[]
    for l,site in enumerate(p.tip):
        mj.mj_jacSite(m,d,j,None,site)
        tip_v.append(j@d.qvel)
        passive_delta.append(j[:,p.v[l,3:]]@(E[3:]@vel[l,:3]-vel[l,3:]))
    mj.mj_energyPos(m,d)
    mj.mj_energyVel(m,d)
    f,count,slip=ground(p)
    return dict(q=d.qpos.copy(),v=d.qvel.copy(),q_tree=d.qpos[p.q],v_tree=vel,
        tip=d.site_xpos[p.tip],tip_v=tip_v,passive_delta=passive_delta,
        eq_J=J.copy(),eq_pos=d.efc_pos[:12].reshape(4,3).copy(),
        eq_vel=(J@d.qvel).reshape(4,3),measure_force=d.efc_force[:12].reshape(4,3).copy(),
        energy=d.energy.copy(),gyro=d.sensor('gyro').data.copy(),
        specific=d.sensor('accelerometer').data.copy(),count=count,slip=slip,fz=f,ncon=d.ncon)

def simulate(cfg,tau,window=None,switch=None):
    p=Plant(cfg)
    m,d=p.m,p.d
    step=cfg['step_us']
    start,end=window or (0,len(tau)*2000)
    assert 0<=start<end<=len(tau)*2000 and start%step==end%step==0
    assert (abs(tau)<=m.actuator_ctrlrange[p.u,1]).all()
    rows=[]
    for t in range(0,end,step):
        if t==switch:
            m.eq_solref[:,0]=PROFILES['RIGID_REFERENCE']['eq_time']
        if cfg['push_us']<=t<cfg['push_end_us']:
            d.xfrc_applied[m.body('base_link').id,:3]=[cfg[k] for k in ('fx','fy','fz')]
        else:
            d.xfrc_applied[:]=0
        mj.mj_forward(m,d) # observation under previously held torque
        if t>=start: row=sample(p)
        if t%2000==0: d.ctrl[p.u]=tau[t//2000]
        mj.mj_step(m,d)
        if d.warning.number.any() or not np.isfinite(d.qvel).all():
            raise RuntimeError(f'physics warning at {t}')
        if t<start: continue
        # implicitfast: constraints still correspond to the pre-step solve.
        force=d.efc_force[:12].reshape(4,3).copy()
        impulse=force*m.opt.timestep
        row.update(us=t,ctrl=d.ctrl[p.u],eq_force=force,eq_impulse=impulse,
                   eq_work=np.sum(impulse*row['eq_vel'],axis=1),
                   motor_work=(d.qpos[p.q[:,:3]]-row['q_tree'][:,:3]).ravel()@d.ctrl[p.u],
                   iterations=d.solver_niter.max(),islands=d.nisland,
                   eq_time=m.eq_solref[0,0])
        rows.append(row)
    return {k:np.asarray([r[k] for r in rows]) for k in rows[0]}

def metrics(a,step):
    first=np.flatnonzero(a['count'].sum(axis=1)>0)
    ef=norm(a['eq_force'])
    e=a['energy'].sum(axis=1)
    jerk=norm(np.diff(a['specific'],axis=0))
    return dict(samples=len(e),first_in_window_us=a['us'][first[0]] if first.size else None,
        pos_peak_mm=1000*norm(a['eq_pos']).max(),speed_peak=norm(a['eq_vel']).max(),
        speed_rms=np.mean(norm(a['eq_vel'])**2)**.5,force_peak=ef.max(),
        peak_impulse=norm(a['eq_impulse']).max(),eq_work_J=a['eq_work'].sum(),
        eq_abs_work_J=abs(a['eq_work']).sum(),delta_energy=e[-1]-e[0],
        motor_work_J=a['motor_work'][:-1].sum(),grf_peak=a['fz'].sum(axis=1).max(),
        iterations_max=a['iterations'].max(),iteration_limit_hits=int(sum(a['iterations']>=100)),
        specific_peak=norm(a['specific']).max(),specific_step_max=jerk.max(initial=0),
        passive_mismatch_peak=norm(a['passive_delta']).max(),
        passive_mismatch_rms=np.mean(norm(a['passive_delta'])**2)**.5)

def record(out,name,cfg,tau,window=None,switch=None,origin=None):
    dest=out/name
    dest.mkdir()
    a=simulate(cfg,tau,window,switch)
    np.savez_compressed(dest/'trace.npz',**a)
    step=cfg['step_us']
    save(dest/'summary.json',dict(config=cfg,window=window,switch_us=switch,origin=origin,
        eq_refsafe_min_s=2*step*1e-6,eq_solimp=Plant(cfg).m.eq_solimp.tolist(),
        **metrics(a,step)))
    return a

def load_tau(path):
    meta=json.loads(path.with_suffix('.json').read_text())
    assert sha(path)==meta['torque_sha256']
    with path.open() as f: assert f.readline().strip().split(',')==['us']+AXES
    seq=np.loadtxt(path,delimiter=',',skiprows=1,ndmin=2)
    assert np.array_equal(seq[:,0],np.arange(len(seq))*2000)
    return meta,seq[:,1:]

def replay(out,path,profile,step,window):
    meta,tau=load_tau(path)
    origin=path.parent
    assert origin.parent.resolve()==out.resolve() and origin.name==meta['source']
    assert sha(origin/'ticks0.csv.gz')==meta['source_sha256']
    with gzip.open(origin/'manifest.json.gz') as f:
        run_info=json.load(f)
    assert run_info['build_identity']==json.loads((out/'binding.json').read_text())['identity']
    assert run_info['config']==meta['config']
    source=read(origin/'ticks0.csv.gz')
    np.testing.assert_array_equal(tau,np.column_stack([source[k+'_sent'] for k in AXES]).astype('f'))
    cfg=meta['config']|dict(step_us=step,eq_time=settings({},False)['eq_time'])|PROFILES[profile]
    name='replay_'+meta['source']+'_'+profile+'_'+str(step)
    return record(out,name,cfg,tau,window,origin=meta)

def probes(out):
    # More than one handover time reveals artifacts from changing stiffness under load.
    meta,tau=load_tau(out/'rr_BASELINE_500/sent.csv')
    for t in [3400000,3516000,3536000]:
        record(out,'switch_'+str(t),meta['config'],tau,[t,3560000],t,meta)
    for profile in PROFILES:
        replay(out,out/'rr_BASELINE_500/sent.csv',profile,500,[3000000,3800000])
        for case in ('free','pulse','loaded'):
            cfg=settings(dict(step_us=500,duration=.06,**PROFILES[profile])|
                (dict(z=.4179,fz=-42,push_end_us=30000) if case=='loaded' else
                 dict(z=1.,hip=0,knee=0)),False)
            tau=np.zeros((30,12))
            if case=='pulse':tau[5:8,2]=.01
            record(out,case+'_'+profile,cfg,tau)
