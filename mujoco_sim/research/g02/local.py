"""Tangent states [dqpos (mj_differentiatePos), dqvel], SI, full free tree."""
from common import *

def linear(p,eps,loaded):
    m,d=p.m,p.d
    n=m.nv
    dt=p.c['step_us']
    motor=p.v[:,:3].ravel()
    def propagate(x):
        z=mj.MjData(m)
        z.qpos[:]=d.qpos
        mj.mj_integratePos(m,z.qpos,x[:n],1.)
        z.qvel[:]=x[n:2*n]
        mj.mj_forward(m,z)
        z.ctrl[p.u]=x[2*n:]
        for j in range(2000//dt):
            mj.mj_forward(m,z)
            if not loaded: assert not z.ncon
            if not j: acc=z.qacc.copy()
            mj.mj_step(m,z)
        return z.qpos.copy(),z.qvel.copy(),acc
    def column(e):
        q,v,a=propagate(e)
        r,w,b=propagate(-e)
        delta=np.zeros(n)
        mj.mj_differentiatePos(m,delta,2*eps,r,q)
        return np.r_[delta,(v-w)/(2*eps),(a-b)/(2*eps)]
    D=np.column_stack([column(e) for e in eps*np.eye(2*n+12)])
    return D[:2*n,:2*n],D[:2*n,2*n:],D[2*n:,2*n:]

def identify(out,profiles,steps):
    path=out/'local'
    path.mkdir()
    rows=[];spectra=[]
    for profile in profiles:
      for pose,angles in POSES.items():
       for dt in steps:
        for loaded in [False,True]:
            z=dict(low=.10943,mid=.28382,near=.4179)[pose] if loaded else 1.
            cfg=settings(angles|dict(z=z,step_us=dt)|PROFILES[profile],False)
            p=Plant(cfg)
            m,d=p.m,p.d
            assert bool(d.ncon)==loaded
            n=m.nv
            v=p.v[:,:3].ravel()
            T=np.zeros((n,18))
            T[:6,:6]=np.eye(6)
            T[p.v.ravel(),6:]=np.kron(np.eye(4),E)
            J=p.J(d)
            assert abs(J@T).max()<1e-7
            M=np.empty((n,n))
            mj.mj_fullM(m,d,M)
            Mr=T.T@M@T
            inv=np.linalg.inv
            H=inv(M)
            reduced=inv(Mr)[6:,6:]
            projected=H-H@J.T@np.linalg.pinv(J@H@J.T,rcond=1e-10)@J@H
            np.testing.assert_allclose(reduced,projected[np.ix_(v,v)],rtol=1e-6,atol=1e-5)
            key=dict(profile=profile,pose=pose,dt_us=dt,initial_contact=int(loaded))
            A,B,G=linear(p,1e-6,loaded)
            A2,B2,G2=linear(p,5e-7,loaded)
            assert np.all(np.isfinite(B))
            Q=np.eye(2*n)[v];V=np.eye(2*n)[v+n]
            # Frozen-target, unsaturated G01 RISE before any load transfer.
            K=48*Q+2*V
            F=A-B@K
            delay=lambda a,b:np.block([[a,b],[-K,np.zeros((12,12))]])
            name=path/('_'.join(map(str,key.values()))+'.npz')
            np.savez_compressed(name,M=M,T=T,J=J,Mr=Mr,A=A,B=B,G=G,K=K,Q=Q,V=V,
                                qpos=d.qpos,qvel=d.qvel,motor_dofs=v,A2=A2,B2=B2,G2=G2)
            for tag,a in [('open',A),('P_only',A-B@(48*Q)),('PD',F),
                          ('PD_half_eps',A2-B2@K),('PD_delay_2ms',delay(A,B)),
                          ('PD_knee_only',A-B[:,2:3]@K[2:3])]:
                ev=np.linalg.eigvals(a)
                lead=ev[np.argmax(abs(ev))]
                spectra.append(key|dict(probe=tag,rho=abs(lead),real=lead.real,imag=lead.imag,
                                   outside=int(sum(abs(ev)>1.0001))))
            for i,k in enumerate(AXES):
                dv=(V@B)[i,i]
                rows.append(key|dict(axis=k,tree_free=1/H[v[i],v[i]],
                    ideal_fixed=1/inv(Mr[6:,6:])[i,i],ideal_free=1/reduced[i,i],
                    ideal_locked_others=Mr[i+6,i+6],instant_gain=G[v[i],i],
                    instant_I=1/G[v[i],i],dq_2ms_per_Nm=(Q@B)[i,i],
                    dv_2ms_per_Nm=dv,response_I=.002/dv,
                    response_gain_half_eps=(V@B2)[i,i],
                    offaxis_gain=norm(np.delete((V@B)[:,i],i)),ncon=d.ncon,
                    max_fd_delta=abs(B2-B).max()))
    table(path/'inertia.csv',rows)
    table(path/'poles.csv',spectra)
