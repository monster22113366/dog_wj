from common import *

def decomposition(out,window,witness_us=3538000):
    source=out/'rr_BASELINE_500'
    d=read(source/'ticks0.csv.gz',True)
    cfg=json.loads((source/'config.json').read_text())
    p=Plant(cfg)
    with np.load(out/'replay_rr_BASELINE_500_BASELINE_500/trace.npz') as file: a=dict(file)
    first,last=window or (3000000,3800000)
    assert a['us'][0]<=first<last<=a['us'][-1]+500
    rows=[]
    for i,t in enumerate(a['us']):
        if t%2000 or t<first or t>=last:continue
        j=t//2000
        assert d['motor_us'][j]==d['imu_us'][j]==t
        q=a['q'][i];v=a['v'][i]
        def field(prefix,keys='xyz'):return np.array([d[prefix+k][j] for k in keys])
        Rh=np.empty(9); Rt=np.empty(9)
        mj.mju_quat2Mat(Rt,q[3:7]);mj.mju_quat2Mat(Rh,field('est','0123'))
        Rt=Rt.reshape(3,3);Rh=Rh.reshape(3,3)
        m=p.m
        p.d.qpos[:]=q
        mj.mj_forward(m,p.d)
        ideal=mj.MjData(m)
        ideal.qpos[:]=q
        ideal.qpos[p.q[:,3:]]=q[p.q[:,:3]]@E[3:].T
        mj.mj_forward(m,ideal)
        for l,leg in enumerate(LEGS):
            pre=leg+'_'
            vs=p.v[l]
            J=np.empty((3,m.nv));Ji=np.empty_like(J)
            mj.mj_jacSite(m,p.d,J,None,p.tip[l])
            mj.mj_jacSite(m,ideal,Ji,None,p.tip[l])
            def obs(k):return field(pre+k+'_')
            vel=v[vs]
            vi=E@vel[:3]
            actual=J@v
            np.testing.assert_allclose(actual,obs('fk_true_velocity_W'),atol=1e-8,rtol=0)
            tip=a['tip'][i,l]
            moment=J[:,3:6]@v[3:6]
            active=J[:,vs[:3]]@vel[:3]
            passive=J[:,vs[3:]]@vel[3:]
            passive_map=J[:,vs[3:]]@vi[3:]
            ideal_joint=Ji[:,vs]@vi
            base=obs('contact_base_velocity_W')
            est=obs('static_velocity_used_W')
            omega=field('gyro_')-field('bias_')
            mapped_rotation=Rh@np.cross(omega,obs('fk'))
            jhat=Rh@Rt.T@ideal_joint
            cf=base+Rh@(np.cross(omega,Rt.T@(tip-q[:3]))+Rt.T@(active+passive))
            np.testing.assert_allclose(v[:3]+moment+active+passive,actual,atol=1e-10)
            if np.isfinite(est).all():
                np.testing.assert_allclose(base+mapped_rotation+jhat,est,atol=2e-5,rtol=0)
            row=dict(us=t,leg=leg,stage=d['stage'][j],phase=d[pre+'phase'][j],
                valid_stages=d['valid_stages'][j],observations=d['observations'][j],
                normal_proxy_N=d[pre+'normal'][j],fz_N=a['fz'][i,l],max_slip=a['slip'][i,l],
                contact_count=a['count'][i,l],true_speed=norm(actual),estimated_speed=norm(est),
                mapped_passive_speed=norm(actual+passive_map-passive),tree_sub_speed=norm(cf))
            for k in ['touch','load','static']:
                for s in ('','_ok','_confidence','_sources','_us'):
                    row[k+s]=d[pre+k+s][j]
            def add(name,x,keys='xyz'):
                for key,value in zip(keys,x):row[name+'_'+key]=value
            add('q',q[p.q[l]],JOINTS);add('dq',vel,JOINTS);add('ideal_dq',vi,JOINTS)
            add('q_WB',q[3:7],'wxyz');add('est_q_WB',field('est','0123'),'wxyz')
            add('omega_B',v[3:6]);add('est_omega_B',omega)
            add('base_W',v[:3]);add('prior_W',base);add('kf_W',field('est_vel_'))
            add('innovation',field('kf_innovation','012') if d['observations'][j]>0 else np.full(3,np.nan))
            add('tip_W',tip);add('rot_W',moment);add('estimated_rot_W',mapped_rotation)
            add('active_W',active);add('passive_W',passive);add('passive_mapped_W',passive_map)
            add('ideal_joint_W',ideal_joint);add('ideal_est_frame_W',jhat)
            add('truth_W',actual);add('estimate_W',est);add('tree_counterfactual_W',cf)
            add('eq_pos',a['eq_pos'][i,l]);add('eq_vel',a['eq_vel'][i,l])
            add('measure_force',a['measure_force'][i,l]);add('solve_impulse',a['eq_impulse'][i,l])
            rows.append(row)
    table(out/'foot.csv.gz',rows)
    witness=[r for r in rows if r['us']==witness_us and r['leg']=='rr']
    if witness:table(out/'rr_witness.csv',witness)
