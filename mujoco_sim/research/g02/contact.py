"""Causal observation export and separate oracle labels. Angles in rad."""
import io, subprocess
from common import *

def pack(path,data):
    with gzip.open(path,'wt',compresslevel=2) as g:
        np.savetxt(g,np.column_stack(list(data.values())),fmt='%.17g',delimiter=',',
                   header=','.join(data),comments='')

def export(folder,path):
    d=read(folder/'ticks0.csv.gz')
    keys='epoch mode vx_ref height_ref yaw_ref stop permit imu_us imu_ok eskf_ok motor_us motor_ok'.split()
    keys+=[f'est{i}' for i in range(4)]+[k+s for k in ('gyro_','bias_','acc_') for s in 'xyz']
    keys+=[k+s for s in ('_q','_dq','_fb','_prev') for k in AXES]
    pack(path/'observations.csv.gz',dict(us=d['tick']*2000)|{k:d[k] for k in keys})
    mask_diagnostics(d)
    points={}; labels=[]
    with gzip.open(folder/'contacts_ticks0.csv.gz','rt') as f:
        for r in csv.DictReader(f):
            key=int(r['tick']),r['leg']
            if float(r['fz_W'])>2:
                points[key]=max(points.get(key,0),np.hypot(float(r['vx_W']),float(r['vy_W'])))
    for l in LEGS:
        contact=d[l+'_contact'];force=d[l+'_grf_z'];slip=d[l+'_slip']
        phase=d[l+'_phase']
        for j,t in enumerate(d['t']):
            supported=force[j]>=20
            loaded_slip=points.get((j,l),np.nan)
            # Labels use only physical state. Plan flags are context, independent of Static.
            tags=[]
            if not contact[j]: tags.append('air')
            if 0<force[j]<5: tags.append('light')
            if supported and slip[j]<.015 and norm([d[l+'_fk_true_velocity_W_'+s][j] for s in 'xyz'])<.025:
                tags.append('still')
            if supported and loaded_slip>.10:tags.append('sliding')
            if phase[j]==1 and contact[j] and j and not contact[j-1]:
                tags.append('swing_recontact')
            if j and force[j]-force[j-1]>25 and d['stage'][j] in (3,4):
                tags.append('transfer_impact')
            labels.append(dict(us=j*2000,leg=l,fz_N=force[j],contact=int(contact[j]),
                max_xy_mps=slip[j] if contact[j] else np.nan,loaded_point_xy_mps=loaded_slip,
                stage=d['stage'][j],phase=phase[j],tags='|'.join(tags)))
    table(path/'truth.csv.gz',labels)
    return d,labels

def stream(batch,path):
    info=json.loads((batch/'binding.json').read_text())
    b=Path(info['identity']['configure'][4])
    verify(b/'dw_sim',info['version'])
    src=b.parent/'source'
    mod=src/'CODE/USER/Component'
    adapter=HERE/'contact_stream.cpp'
    lib=b/'core/libdw_control_core.a'
    exe=path/'contact_stream'
    args=['c++','-O3','-std=c++17','-I',str(src/'mujoco_sim/include'),'-I',str(mod/'eskf'),
          '-I',str(mod/'control_core/include'),str(adapter),str(src/'mujoco_sim/src/controller.cpp'),str(lib),'-lm','-o',str(exe)]
    subprocess.run(args,check=True)
    save(path/'build.json',dict(A=info['A_sha256'],command=args,archive_sha256=sha(lib),
                                exe_sha256=sha(exe),adapter_sha256=sha(adapter)))
    return exe

def classify(out):
    base=out/'dataset'
    base.mkdir()
    batches=[out]+sorted((out/'candidates').glob('*/'))
    counts=[];cases={}
    programs={}
    for b in batches:
        tag='G01' if b==out else b.name
        path=base/tag
        path.mkdir()
        programs[tag]=stream(b,path)
    for case in ['rr','near','push','low']:
        src=out/(case+'_BASELINE_500')
        path=base/case
        path.mkdir()
        d,labels=export(src,path)
        with gzip.open(path/'observations.csv.gz','rt') as f:obs=f.read()
        for tag,exe in programs.items():
            res=subprocess.run([exe,exe.parent],input=obs,capture_output=True,text=True,check=True)
            a=np.loadtxt(io.StringIO(res.stdout),delimiter=',')
            np.testing.assert_array_equal(a[:,0],d['tick']*2000)
            fields=['us','valid_stages']+[l+'_'+k for l in LEGS for k in ('ok','static','confidence','sources')]+['kf_v'+s for s in 'xyz']
            pack(exe.parent/(case+'.csv.gz'),dict(zip(fields,a.T)))
            if tag=='G01':
                np.testing.assert_array_equal(a[:,1],d['valid_stages'])
                for l,leg in enumerate(LEGS):
                    ref=d[leg+'_static_confidence']
                    valid=np.isfinite(ref)
                    np.testing.assert_allclose(a[valid,4+4*l],ref[valid],atol=1e-6,rtol=0)
                good=np.isfinite(d['est_vel_x'])
                np.testing.assert_allclose(a[good,-3:],vec(d,'est_vel_')[good],atol=1e-6,rtol=0)
            for label in ['still','sliding','light','air','swing_recontact','transfer_impact','rr_witness']:
                group=[]
                for r in labels:
                    i=r['us']//2000
                    if label=='rr_witness':
                        if (case,r['leg'],r['us'])!=('rr','rr',3538000):continue
                    elif label not in r['tags'].split('|'):continue
                    if not (int(d['valid_stages'][i])&4) or not np.isfinite(d['stage'][i]):continue
                    l=LEGS.index(r['leg'])
                    start=2+l*4
                    ok,static,conf,sources=a[i,start:start+4]
                    group.append('skipped' if not (int(a[i,1])&4) else 'unknown' if not ok else 'yes' if static else 'no')
                    if tag=='G01' and (label not in cases or label=='sliding' and case=='push' and r['us']>3200000):
                        cases[label]=dict(case=case,**r)
                if group:
                    counts.append(dict(case=case,label=label,variant=tag,n=len(group),
                         **{s:group.count(s) for s in ['yes','no','unknown','skipped']}))
    table(base/'counts.csv',counts)
    table(base/'examples.csv',list(cases.values()))
