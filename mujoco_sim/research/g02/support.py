"""Independent M/J check, quasi-static loaded local response and spectral audit."""
import copy
from replay import *

def audit(out):
    path=out/'support'
    path.mkdir()
    rows=[]
    for name,pose in POSES.items():
        p=Plant(settings(pose|dict(z=1.),False))
        J=p.J(p.d)
        R=p.d.efc_R
        assert len(R)==12
        m=np.empty((26,26))
        mj.mj_fullM(p.m,p.d,m)
        predicted=np.linalg.inv(m+J.T@np.diag(1/R)@J)[:,p.v[:,:3].ravel()]
        np.savez(path/(name+'.npz'),R=R,projected=predicted)
        for profile in PROFILES:
            for dt in STEPS:
                g=np.load(out/f'local/{profile}_{name}_{dt}_0.npz')['G']
                # Very small perturbations can cross the solver's termination criterion.
                # Retain both errors and independently check the analytic response at 1 mNm.
                m0=p.m
                m0.opt.timestep=dt*1e-6
                m0.eq_solref[:,0]=PROFILES[profile].get('eq_time',.004)
                def impulse(u):
                    z=mj.MjData(m0)
                    z.qpos[:]=p.d.qpos
                    mj.mj_forward(m0,z)
                    z.ctrl[p.u]=u
                    mj.mj_forward(m0,z)
                    return z.qacc.copy()
                robust=np.column_stack([(impulse(u)-impulse(-u))/.002 for u in .001*np.eye(12)])
                rows.append(dict(pose=name,profile=profile,dt=dt,max_abs_micro=abs(g-predicted).max(),
                                 max_abs_milli=abs(robust-predicted).max()))
                np.testing.assert_allclose(robust,predicted,atol=1e-5,rtol=1e-7)
    table(path/'instant.csv',rows)
    meta,tau=load_tau(out/'near_BASELINE_500/sent.csv')
    loaded=[]
    for label,switch in [('baseline',None),('reference',3600000)]:
        cfg=meta['config']
        a=record(path,label,cfg,tau,[3600000,3900000],switch,meta)
        p=Plant(cfg)
        m,d=p.m,p.d
        t0=3800000
        for t in range(0,t0,500):
            if t==switch:m.eq_solref[:,0]=.002
            mj.mj_forward(m,d)
            d.ctrl[p.u]=tau[t//2000]
            mj.mj_step(m,d)
        np.testing.assert_array_equal(d.qpos,a['q'][400])
        def advance(e):
            z=copy.copy(d)
            z.ctrl[p.u]=tau[t0//2000]+e
            for _ in range(4):
                mj.mj_forward(m,z)
                mj.mj_step(m,z)
            return z.qvel
        def jac(eps):
            return np.column_stack([(advance(e)-advance(-e))/(2*eps) for e in eps*np.eye(12)])
        g=jac(1e-4);g2=jac(5e-5)
        np.savez(path/(label+'.npz'),gain=g,half=g2,dofs=p.v)
        for k,key in enumerate(AXES):
            j=p.v[k//3,k%3]
            loaded.append(dict(label=label,axis=key,t_us=t0,fz=a['fz'][400,k//3],
                tip_speed=norm(a['tip_v'][400,k//3]),response_I=.002/g[j,k],
                response_I_half=.002/g2[j,k],eq_mm=1000*norm(a['eq_pos'][400,k//3]),
                passive_error=norm(a['passive_delta'][400,k//3])))
    table(path/'loaded.csv',loaded)
    spectrum=[]
    for profile in PROFILES:
        a=dict(np.load(out/f'replay_attitude_BASELINE_500_{profile}_125/trace.npz'))
        for field in ['specific','eq_vel','eq_force','fz','passive_delta']:
            x=a[field].reshape(len(a['us']),-1)
            y=(x-x.mean(axis=0))*np.hanning(len(x))[:,None]
            power=(abs(np.fft.rfft(y,axis=0))**2).sum(axis=1)
            freq=np.fft.rfftfreq(len(x),.000125)
            spectrum.append(dict(profile=profile,field=field,peak_hz=freq[power.argmax()],
                                 fraction_gt500=power[freq>500].sum()/power.sum()))
    table(path/'spectra.csv',spectrum)
