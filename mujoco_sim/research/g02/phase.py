import io,subprocess
from common import *

def angle(q,r):
    return np.degrees(2*np.arccos(np.clip(abs((q*r).sum(axis=1))/(norm(q)*norm(r)),0.,1.)))

def tilt(q):
    return np.degrees(np.arccos(np.clip(1-2*(q[:,1]**2+q[:,2]**2)/norm(q)**2,-1,1)))

def phase(out,binary,profiles,phases):
    path=out/'phase'
    path.mkdir()
    src=binary.parents[1]/'source/CODE/USER/Component/eskf'
    adapter=HERE/'eskf_stream.c'
    exe=path/'eskf_stream'
    args=['cc','-O3','-DNDEBUG','-I',str(src),str(adapter),str(src/'eskf.c'),'-lm','-o',str(exe)]
    subprocess.run(args,check=True)
    save(path/'build.json',dict(command=args,sha256={p.name:sha(p) for p in [adapter,src/'eskf.c',src/'eskf.h',exe]}))
    summary=[]
    for profile in profiles:
        for step in [125,500]:
            if step==500 and profile!='BASELINE':continue
            origin=out/f'replay_attitude_BASELINE_500_{profile}_{step}/trace.npz'
            with np.load(origin) as f: a=dict(f)
            ref=a['specific'][::1000//step]
            for offset in ([0] if step==500 else phases):
                if not (0<=offset<1000 and offset%step==0):raise ValueError(offset)
                sel=np.where(a['us']%1000==offset)[0]
                t=a['us'][sel];q=a['q'][sel,3:7];f=a['specific'][sel]
                name=f'{profile}_{step}_{offset}'
                inputs=np.column_stack([t,a['gyro'][sel],f])
                # float32 matches the Bridge packet; publish and ESKF consume immediately.
                inputs[:,1:]=inputs[:,1:].astype('f')
                b=io.StringIO()
                np.savetxt(b,inputs,fmt='%.17g')
                (path/(name+'.imu')).write_text(b.getvalue())
                proc=subprocess.run([exe],input=b.getvalue(),text=True,capture_output=True,check=True)
                est=np.loadtxt(io.StringIO(proc.stdout),delimiter=',',skiprows=1)
                np.testing.assert_array_equal(est[:,0],t)
                if step==500:
                    raw=read(out/'attitude_BASELINE_500/imu0.csv.gz')
                    np.testing.assert_allclose(vec(raw,'post_','wxyz'),est[:,1:5],rtol=0,atol=1e-7)
                err=angle(q,est[:,1:5]);diff=norm(f-ref)
                j=174
                summary.append(dict(profile=profile,step=step,phase=offset,peak_df=diff.max(),
                    peak_us=t[diff.argmax()],df_cycle174=diff[j],qerr_cycle174=err[j],
                    tilt_true=tilt(q)[j],tilt_est=tilt(est[:,1:5])[j],
                    peak_deg=err.max(),accepted=sum(est[:,5]==1),trajectory_sha=sha(origin)))
                np.savetxt(path/(name+'.csv'),np.column_stack([t,t,t,inputs[:,1:],est[:,1:],q,err,diff,
                    a['fz'][sel].sum(axis=1),norm(a['measure_force'][sel]).max(axis=1)]),
                    fmt='%.17g',delimiter=',',comments='',header='capture_us,publish_us,eskf_consume_us,gx,gy,gz,fx,fy,fz,est_w,est_x,est_y,est_z,update,innovation,nis,true_w,true_x,true_y,true_z,error_deg,delta_specific_norm,pad_fz_N,measure_eq_peak_N')
    table(path/'summary.csv',summary)
