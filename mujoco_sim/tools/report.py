"""Render the shared controller timeline. All derived signals stay offline."""
import os
import sys
import json
from pathlib import Path
import numpy as np
out=Path(sys.argv[1])
os.environ.setdefault('MPLCONFIGDIR',str(out.parent/'.mpl'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

plt.rcParams.update({'font.size':9,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.prop_cycle':plt.cycler(color=['#10669c','#d76724','#179373','#914f9b','#94832c','#cc4778'])})
legs=['fr','rr','rl','fl']
meta=json.loads((out/'manifest.json').read_text())
core=meta['binary']=='dw_sim'


def angles(q):
    w,x,y,z=q
    return np.array([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),
                     np.arcsin(np.clip(2*(w*y-z*x),-1,1)),
                     np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))])


def plot(path,pdf):
    with path.open() as f:
        columns=f.readline().strip().split(',')
        data=np.loadtxt(f,delimiter=',',ndmin=2)
    if not data.size:
        return
    d=dict(zip(columns,data.T,strict=True))
    t=d['t']
    from plot_semantics import mask_diagnostics
    events=[]
    if 'reason' in d:
        faults=np.flatnonzero(d['reason']>0)
        if len(faults):events.append((t[faults[0]],'first reason'))
    for key in ('mode','stage','torque_valid'):
        if key in d:
            events.extend((t[j],key) for j in np.flatnonzero(np.diff(d[key])!=0)+1)

    mask_diagnostics(d)
    def group(k,seq='xyz'):
        return np.array([d[k+str(i)] for i in seq])
    def page(title,panels,cols=2):
        rows=(len(panels)+cols-1)//cols
        fig,axs=plt.subplots(rows,cols,figsize=(14,max(5,2.32*rows)),squeeze=False,layout='constrained')
        fig.suptitle(f"dog_wj   /   {meta['binary']}   /   {path.stem}     •     {title}",fontsize=15,color='#173453')
        for ax,panel in zip(axs.flat,panels):
            label,*lines=panel
            for name,values in lines:
                if isinstance(values,str):
                    if values not in d:
                        continue
                    values=d[values]
                if isinstance(values,tuple):
                    ax.plot(*values,label=name,lw=1.2)
                    ax.set_xlabel('X [m]')
                else:
                    ax.plot(t,values,label=name,lw=1.15)
                    ax.set_xlabel('Time [s]')
            if ax.get_xlabel()=='Time [s]':
                for when,event_label in events:
                    ax.axvline(when,color='gray',alpha=.2,lw=.7)
                    ax.text(when,.99,event_label,transform=ax.get_xaxis_transform(),rotation=90,va='top',fontsize=5,color='gray')
            ax.grid(alpha=.21)
            ax.set_title(label,loc='left',fontsize=10)
            ax.legend(fontsize=7,ncols=3,loc='best')
        for ax in list(axs.flat)[len(panels):]:
            ax.axis('off')
        pdf.savefig(fig)
        if title.startswith('Motion'):
            fig.savefig(out/(path.stem+'.png'),dpi=120)
        plt.close(fig)
    q=group('quat',range(4))
    est=group('est',range(4))
    est[:,d['eskf_ok']==0]=np.nan
    a,b=angles(q),angles(est)
    def heading(v,y):
        return [np.cos(y)*v[0]+np.sin(y)*v[1],-np.sin(y)*v[0]+np.cos(y)*v[1],v[2]]
    def yaw_rate(w,r):
        return (w[1]*np.sin(r[0])+w[2]*np.cos(r[0]))/np.cos(r[1])
    v=heading(group('vel_'),a[2])
    ve=heading(group('est_vel_'),b[2]) if core else [np.nan*t]*3
    # mask_diagnostics has already checked each field's source and stage.
    # A later execution fault does not invalidate this tick's completed KF.
    active=core and np.any(np.isfinite(d['height_est']))
    tracks=[('truth',(d['pos_x'],d['pos_y']))]
    if active:
        tracks.append(('KF',(d['est_pos_x'],d['est_pos_y'])))
    panels=[]
    for j,k in enumerate(['Forward H','Lateral H','Vertical W']):
        panels.append((k+' [m/s]',('truth',v[j]),*([('KF',ve[j])] if active else []),*([('command','vx_ref')] if not j else [])))
    panels.extend([('Base height [m]',('truth','pos_z'),('command','height_ref'),*([('KF','height_est')] if active else [])),
                   ('Yaw rate [rad/s]',('truth',yaw_rate(group('omega_'),a)),('gyro + ESKF',yaw_rate(group('gyro_')-group('bias_'),b)),('command','yaw_ref')),
                   ('Path / Y [m]',*tracks)])
    for j,k in enumerate(['Roll','Pitch','Yaw']):
        panels.append((k+' [rad]',('truth',a[j]),('ESKF',b[j])))
    panels.append(('Attitude error [rad]',('geodesic',2*np.arccos(np.clip(abs(np.sum(q*est,axis=0))/np.linalg.norm(est,axis=0),0,1)))))
    page('Motion  |  '+('active stages observed' if active else 'no active control stage'),panels)
    def series(title,keys):
        return (title,*[(k,k) for k in keys])
    panels=[series('Specific force [m/s²]',['acc_'+x for x in 'xyz']),series('Gyroscope [rad/s]',['gyro_'+x for x in 'xyz']),
            series('ESKF variance [rad²]',['P0','P1','P2']),series('ESKF innovation / NIS',['innovation','nis'])]
    if active:
        for key,unit in [('pos_','m'),('vel_','m/s')]:
            panels.append((f'KF error W [{unit}]',*zip('xyz',group('est_'+key)-group(key))))
        panels.append(('Height error [m]',('KF',d['height_est']-d['pos_z'])))
        if 'kf0' in d:
            panels.extend([series('KF variance '+unit,['kf'+str(j) for j in indices]) for unit,indices in [('position [m²]',range(3)),('velocity [m²/s²]',range(3,6)),('feet [m²]',range(6,18))]])
    if 'eskf_attempt' in d:
        panels.extend([series('ESKF effective variance multiplier [1]', ['eskf_r_scale']),
                       series('ESKF update / NIS availability', ['update','eskf_nis_valid'])])
    if 'kf_innovation_us' in d:
        panels.extend([series('Latest consumed foot innovation W [m/s]', ['kf_innovation'+str(j) for j in range(3)]),
                       series('Fresh observations / last leg index', ['observations','kf_innovation_leg'])])
    page('Estimation',panels)
    if 'rr_rate_uncertain' in d:
        panels=[]
        for leg in legs:
            prefix=leg+'_'
            panels.extend([series(leg.upper()+' / 1 = rate uncertain, not a slip label',
                                   [prefix+k for k in ('rate_uncertain','static','recovery_candidate','kf_consumed')]),
                           series(leg.upper()+' / endpoint minus secant [rad/s]',
                                   [prefix+k+'_rate_error' for k in ('roll','hip','knee_motor')]),
                           (leg.upper()+' / sample ages [ms]',
                             ('last loaded anchor',(1e6*t-d[prefix+'anchor_us'])/1000),
                             ('consumed',(1e6*t-d[prefix+'kf_observed_us'])/1000))])
        page('DW_DIAG_REV 3  |  confidence unavailable during uncertain rates',panels,3)
    panels=[]
    for l in legs:
        k=l+'_'
        panels.extend([series(l.upper()+' contact / state', [k+x for x in ['contact','touch','load','static','phase']]),
                       series('Reaction [N]',[k+x for x in ['grf_z','normal','force_z']]),
                       ('Slip [m/s]',('pad XY max',np.where(d[k+'contact']!=0,d[k+'slip'],np.nan)))])
    page('Foot contacts  |  phase 0 stance, 1 swing, 2 loading',panels,3)
    if active:
        page('Gait timeline  |  0 stance, 1 swing, 2 loading',[
            (l.upper(),('phase',l+'_phase'),('pad contact',l+'_contact'),('weight',l+'_weight')) for l in legs],1)
        panels=[]
        for l in legs:
            k=l+'_'
            panels.append(series(l.upper()+' confidence',[k+x+'_confidence' for x in ['touch','load','static']]))
            for x in 'xyz':
                panels.append((l.upper()+' / '+x+' W [m]',('goal',k+'goal_'+x),('truth',k+'foot_'+x)))
        page('Gait  |  world coordinates, origin offsets retained',panels,4)
        panels=[series('Frequency [Hz] / duty',['hz','duty']),series('Clearance / height [m]',['clearance','accepted_h']),
                ('Nominal stride [m]',('vx / cadence',np.divide(d['accepted_vx'],d['hz'],out=np.full_like(t,np.nan),where=np.isfinite(d['hz'])&(d['hz']>0)))),
                series('Support weights',[l+'_weight' for l in legs])]
        for l in legs:
            panels.append(series(l.upper()+' QP force W [N]',[l+'_force_'+x for x in 'xyz']))
        page('Gait adaptation and allocation',panels)
        page('Wrench and solver',[(name,*[(k,k+str(j)) for k in ['desired','allocated','error']]) for j,name in enumerate(['Fx [N]','Fy [N]','Fz [N]','Mx [N m]','My [N m]','Mz [N m]'])]+[series('Solver',['qp','sweeps']),series('QP residuals',['gap','violation'])])
    if 'rise_error' in d:
        page('RISE, transfer and guard',[
            series('RISE error [rad]', ['rise_error','rise_load_error']),
            series('RISE speed [rad/s]', ['rise_speed']),
            series('Height error [m] / transfer', ['rise_height_error','transfer']),
            series('Guard lengths [m]', ['guard_distance','guard_arm']),
            series('Guard failure bits', ['guard_reason']),
            series('Diagnostic identity', ['valid_stages','rise_diag_valid','guard_diag_valid','joint_ref_valid'])])
        page('Foot velocity comparison  |  W frame, FK reference point',[
            (l.upper()+' / '+x+' [m/s]', ('truth',l+'_fk_true_velocity_W_'+x),
             ('kinematic + pre-KF base',l+'_static_velocity_used_W_'+x),
             ('KF base', 'est_vel_'+x)) for l in legs for x in 'xyz'],3)
    if 'fr_branch' in d:
        page('Closed chain  |  passive angle minus nominal branch',[
            (l.upper()+' [rad]',('knee',l+'_branch'),('rod',l+'_rod_error')) for l in legs])
    for title,keys in [('Angle [rad]',['true','q','ref']),('Speed [rad/s]',['vtrue','dq','speed_ref']),('Torque [N m]',['request','sent','fb'])]:
        page(title,[(l.upper()+' '+j,*[(k,l+'_'+j+'_'+k) for k in keys]) for l in legs for j in ['roll','hip','knee_motor']],3)
    page('Timing and health  |  host only',[series('State',['mode','actual_mode','stage','health']),series('Interlocks',['stop','permit','imu_ok','motor_ok','request_stop']),
        series('Epoch / reason mask',['epoch','reason']),series('Loop residual [m]',['residual']),
        series('Host cost [µs]',['sample_us','control_us','physics_us']),series('Periods [s]',['dt','control_dt']),
        ('Cumulative real-time factor',('sim / wall',t/np.maximum(d['wall_s'],1e-9))),
        series('Stage cost [µs]' if 'profile_0' in d else 'Contacts',[k for k in d if k.startswith('profile_')] or ['contacts'])])


with PdfPages(out/'analysis.pdf') as pdf:
    for path in sorted(out.glob('ticks*.csv')):
        if path.stat().st_size:
            plot(path,pdf)
