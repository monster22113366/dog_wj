"""Six-axis ground reactions about whole-system COM. Offline only."""
from replay import *
from phase import angle,tilt
from collections import defaultdict

def ground_history(folder):
    meta,tau=load_tau(folder/'sent.csv')
    p=Plant(meta['config'])
    m,d=p.m,p.d
    root=m.body('base_link').id
    assert not np.any(d.xfrc_applied) and m.opt.timestep==.0005
    out=[]
    contact=[]
    for t in range(0,1700000,500):
        mj.mj_forward(m,d)
        mj.mj_subtreeVel(m,d)
        com=d.subtree_com[root].copy()
        v=d.subtree_linvel[root].copy()
        L=d.subtree_angmom[root].copy()
        a={'us':t,'z':d.qpos[2],'pitch_deg':np.degrees(np.arcsin(-d.xmat[root,6])),
           'roll_deg':np.degrees(np.arctan2(d.xmat[root,7],d.xmat[root,8])),
           'omega_y_B':d.qvel[4]}
        def add(name,vals):
            a.update({name+'_'+s:x for s,x in zip('xyz',vals)})
        add('com',com);add('com_v',v);add('L',L)
        if t%2000==0:d.ctrl[p.u]=tau[t//2000]
        mj.mj_step(m,d)
        if d.warning.number.any():raise RuntimeError(t)
        groups=defaultdict(lambda:np.zeros(6))
        for j,c in enumerate(d.contact):
            if p.floor not in c.geom or c.efc_address<0:continue
            g=int(sum(c.geom)-p.floor)
            s=1 if c.geom[0]==p.floor else -1
            loc=np.empty(6)
            mj.mj_contactForce(m,d,j,loc)
            w=c.frame.reshape(3,3).T*s
            f=w@loc[:3];mom=w@loc[3:]+np.cross(c.pos-com,f)
            group=LEGS[p.pad.index(g)] if g in p.pad else 'other'
            vec6=np.r_[f,mom]
            groups[group]+=vec6
            if g not in p.pad:
                contact.append(dict(us=t,geom=m.geom(g).name,body=m.body(m.geom_bodyid[g]).name,
                                    fx=f[0],fy=f[1],fz=f[2],my=mom[1]))
        for k in [*LEGS,'other']:
            add(k+'_force',groups[k][:3]);add(k+'_moment',groups[k][3:])
        total=sum(groups.values())
        add('ground',total[:3]);add('moment',total[3:])
        out.append(a)
    return out,contact,m.body_subtreemass[root]

def study(root):
    dest=root/'rise'
    dest.mkdir()
    f=root/'Batch01/lowLong_BASELINE_500'
    history,contacts,mass=ground_history(f)
    table(dest/'ground.csv.gz',history)
    table(dest/'non_pad.csv.gz',contacts)
    d=read(f/'ticks0.csv.gz',True)
    a={k:np.array([x[k] for x in history]) for k in history[0]}
    np.testing.assert_allclose(a['z'][::4],d['pos_z'][:850],atol=1e-10,rtol=0)
    tv=tilt(vec(d,'quat','0123'));ev=tilt(vec(d,'est','0123'))
    front=a['fr_force_z']+a['fl_force_z']
    rear=a['rr_force_z']+a['rl_force_z']
    intervals=[]
    edges=[0,46000,120000,900000,1200000,1300000,1400000,1450000,1500000,1550000,1600000,1638000,1698000]
    for start,end in zip(edges,edges[1:]):
        i,j=start//500,end//500
        weight=mass*9.81
        r=dict(start_us=start,end_us=end,front_N=front[i:j].mean(),rear_N=rear[i:j].mean(),
            non_pad_N=a['other_force_z'][i:j].mean(),mean_load_bw=a['ground_z'][i:j].mean()/weight,
            dPz=mass*(a['com_v_z'][j]-a['com_v_z'][i]),
            vertical_impulse=(a['ground_z'][i:j]-weight).sum()*.0005,
            dLy=a['L_y'][j]-a['L_y'][i],angular_impulse=a['moment_y'][i:j].sum()*.0005)
        for k in [*LEGS,'other']:r[k+'_angular_impulse']=a[k+'_moment_y'][i:j].sum()*.0005
        intervals.append(r)
    table(dest/'balance.csv',intervals)
    def where(mask,delta=2000):
        ids=np.flatnonzero(mask)
        return int(ids[0]*delta) if ids.size else None
    end=820
    valid=d['t']<=1.638
    tau=np.column_stack([d[k+'_sent'] for k in AXES])
    report=dict(mass=mass,first_non_pad_us=where(a['other_force_z']>1,500),
        last_non_pad_us=int(a['us'][a['other_force_z']>1][-1]),
        non_pad_bodies=sorted({r['body'] for r in contacts if r['fz']>1}),
        peak_com_vz=a['com_v_z'][:3277].max(),peak_com_vz_us=a['us'][a['com_v_z'][:3277].argmax()],
        peak_tau=abs(tau[:end]).max(),max_transfer=np.nanmax(d['transfer'][:end]),
        max_QP_F=np.nanmax(abs(np.column_stack([d[l+'_force_z'][:end] for l in LEGS]))),
        last_front_load_us=int(a['us'][(front>1)&(a['us']<=1638000)][-1]),
        true_tilt_5=where(tv>5),true_tilt_10=where(tv>10),
        true_tilt_limit=where(tv>np.degrees(np.arccos(.955))),
        est_tilt_limit=where(ev>np.degrees(np.arccos(.955))),
        fault=where(d['health']==2),pre_fault_peak_pitch_rate_B=abs(a['omega_y_B'][:3277]).max())
    save(dest/'events.json',report)
    rows=[]
    for j in range(850):
        i=j*4
        row=dict(us=i*500,z=a['z'][i],z_est=d['height_est'][j],tilt=tv[j],est_tilt=ev[j],
               pitch=a['pitch_deg'][i],roll=a['roll_deg'][i],omega_y=a['omega_y_B'][i],
               com_vz=a['com_v_z'][i],front_N=front[i],rear_N=rear[i],non_pad_N=a['other_force_z'][i],
               My=a['moment_y'][i],Ly=a['L_y'][i],tau_max=abs(tau[j]).max())
        for k in ['valid_stages','health','reason','transfer','observations','torque_valid']:
            row[k]=d[k][j]
        for l in LEGS:
            for k in ['touch','load','static','rate_uncertain','normal','slip','closure_norm']:
                row[l+'_'+k]=d[l+'_'+k][j] if k!='slip' or d[l+'_contact'][j] else np.nan
            for q in ('hip','knee_motor'):
                key=l+'_'+q
                row[key+'_tracking']=d[key+'_ref'][j]-d[key+'_q'][j]
        rows.append(row)
    table(dest/'timeline.csv',rows)
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(5,1,sharex=True,figsize=(12,11),layout='constrained')
    x=a['us']/1e6
    for ax,ylabel,lines in zip(axes,['Height [m]','Vertical force [N]','COM speed [m/s]','Pitch moment [Nm]','Angle [deg]'],[
        {'base':a['z'],'KF':d['height_est'][:850]},{'front':front,'rear':rear,'non-pad':a['other_force_z']},
        {'vertical':a['com_v_z'],'longitudinal':a['com_v_x']},{'ground about COM':a['moment_y']},
        {'pitch':a['pitch_deg'],'true tilt':tv[:850],'estimated tilt':ev[:850]}]):
        for label,y in lines.items():ax.plot(x if len(y)==len(x) else x[::4],y,label=label)
        ax.axvline(1.638,color='#b33138',ls='--');ax.set_ylabel(ylabel)
        ax.set_xlim(.83,1.69);ax.legend(loc='center left',bbox_to_anchor=(1,.5));ax.grid(alpha=.2)
    axes[0].set_title('A Batch01   /   Folded rise, BASELINE   /   red line: first DW_ATTITUDE',loc='left')
    axes[-1].set_xlabel('Simulation time [s]')
    fig.savefig(dest/'rise.png',dpi=140)
    plt.close(fig)

if __name__=='__main__':study(Path(sys.argv[1]))
