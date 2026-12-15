"""Independent physics-only study. No controller or estimator implementation."""
import csv,gzip,json,hashlib
from pathlib import Path
import numpy as np
import mujoco as mj
from derive import root,target
from build_identity import require
E=root/'docs/CLASS_CTRL/G01_B_R1/evidence'
binary=Path((root/'build-current.txt').read_text().strip())/'dw_sim'
identity=require(binary)
(E/'build_identity.json').write_text(json.dumps(identity,indent=2))
legs=('fr','rr','rl','fl');names=('roll','hip','knee_motor','knee_passive','rod_passive')

def setup(dt,kind='stand'):
 m=mj.MjModel.from_xml_path(str(target));m.opt.timestep=dt
 floor=m.geom('floor').id;m.geom_priority[floor]=100
 d=mj.MjData(m)
 q=np.array([[m.joint(l+'_'+j).qposadr[0] for j in names] for l in legs])
 if kind=='stand':d.qpos[q]=[0,-1,.6,1.6,-1.6];d.qpos[2]=.4202756
 else:d.qpos[2]=.12
 mj.mj_forward(m,d)
 return m,d,q

def run(label,dt,mode='zero',eq=.004,imp=.9,ct=.02,it=100,tol=1e-8,integrator=3,z=None):
 m,d,q=setup(dt);m.opt.integrator=integrator;m.opt.iterations=it;m.opt.tolerance=tol
 m.eq_solref[:,0]=eq;m.eq_solimp[:,0]=imp
 m.geom_solref[m.geom('floor').id,0]=ct
 if z is not None:d.qpos[2]=z
 rows=[]
 for step in range(round(.6/dt)):
  us=round(step*dt*1e6)
  d.ctrl[:]=0
  if mode=='pulse' and us<20000:d.ctrl[m.actuator('fr_knee_motor_actuator').id]=.2
  if mode=='load' and 150000<=us<350000:d.xfrc_applied[m.body('base_link').id,2]=-40
  else:d.xfrc_applied[:]=0
  if mode=='replay':d.ctrl[:]=replay[min(us//2000,len(replay)-1)]
  mj.mj_forward(m,d)
  if us%2000==0:
   row=[us*1e-6,*d.qpos[:3],d.ncon,int(d.solver_niter[0])]
   for l,qs in zip(legs,q):
    err=d.site(l+'_rod_E').xpos-d.site(l+'_shank_E').xpos
    row.extend([*err,np.linalg.norm(err),d.qpos[qs[3]]-d.qpos[qs[2]]+d.qpos[qs[1]],d.qpos[qs[4]]+d.qpos[qs[2]]-d.qpos[qs[1]]])
   fz=0
   for k in range(d.ncon):
    force=np.zeros(6);mj.mj_contactForce(m,d,k,force)
    fz+=(d.contact[k].frame.reshape(3,3).T@force[:3])[2]
   row.extend([fz,*d.qpos[q].flat]);rows.append(row)
  mj.mj_step(m,d)
 a=np.array(rows)
 header=['t','x','y','z','contacts','iterations']+[l+'_'+x for l in legs for x in ('ex','ey','ez','norm','passive','rod')]+['contact_fz']+[l+'_'+j for l in legs for j in names]
 with gzip.open(E/(label+'.csv.gz'),'wt') as f:
  w=csv.writer(f);w.writerow(header);w.writerows(rows)
 norms=a[:,[9,15,21,27]]
 return dict(dt=dt,mode=mode,eq_time=eq,eq_imp=imp,eq_effective_time=max(eq,2*dt),refsafe=bool(m.opt.disableflags&mj.mjtDisableBit.mjDSBL_REFSAFE)==False,contact_time=ct,iterations=it,tolerance=tol,integrator=integrator,peak=norms.max(0).tolist(),rms=np.sqrt(np.mean(norms**2,0)).tolist(),last_mean=norms[-50:].mean(0).tolist(),final_z=a[-1,3],max_solver_iterations=int(a[:,5].max()))

# Frozen requests taken from a real linked core run, held at integer 2 ms.
from run import run as original_experiment
def experiment(*a,**kw):return original_experiment(*a,**kw,frozen=True)
stand=experiment(binary,dict(duration=5,commands=[[20000,1,0,.36,0,0]]))
with (stand/'ticks0.csv').open() as f:
 raw=list(csv.DictReader(f))
replay=np.array([[float(r[l+'_'+j+'_sent']) for l in legs for j in names[:3]] for r in raw])
with gzip.open(E/'frozen_torque.csv.gz','wt') as f:
 np.savetxt(f,replay,delimiter=',')
summary={'build':str(binary.parent),'source_run':str(stand),'model_sha256':hashlib.sha256(target.read_bytes()).hexdigest(),'runs':{}}
for dt in (.001,.0005,.00025,.000125):
 for mode in ('zero','pulse','load','replay'):
  label=f'{mode}-{round(dt*1e6)}';summary['runs'][label]=run(label,dt,mode)
for k,opts in {'eq002':dict(eq=.002),'eq008':dict(eq=.008),'imp08':dict(imp=.8),'contact005':dict(ct=.005),'contact04':dict(ct=.04),'iter300':dict(it=300),'tol10':dict(tol=1e-10),'euler':dict(integrator=0),'gap':dict(z=.43)}.items():
 summary['runs'][k]=run(k,.0005,'replay',**opts)
summary['closed_loop']=[]
for dt in (1000,500,250,125):
 path=experiment(binary,dict(duration=.6,step_us=dt,commands=[[20000,1,0,.36,0,0]]))
 # Full-rate IMU contains prediction and posterior, truth remains offline.
 shutil=None
 import shutil
 shutil.copyfile(path/'imu0.csv',E/f'imu-{dt}.csv')
 with (path/'ticks0.csv').open() as f:
  r=list(csv.DictReader(f))
 fault=next((x for x in r if float(x['reason'])>0),None)
 summary['closed_loop'].append(dict(step_us=dt,run=str(path),first_reason=None if fault is None else {k:fault[k] for k in ('t','reason','stage','valid_stages','pos_z','residual')}))
 for name in ('ticks0.csv','manifest.json','core_params.txt'):
  with (path/name).open('rb') as f,gzip.open(E/f'closed-{dt}-{name}.gz','wb') as g:shutil.copyfileobj(f,g)
(E/'numerical.json').write_text(json.dumps(summary,indent=2))
# Pose-dependent geometry, including whole-body pitch.
pads=[]
for label,r,h,k,pitch in [('fold',0,0,0,0),('stand',0,-1,.6,0),('roll',.3,-1,.6,0),('pitch',0,-1,.6,.2),('swing',0,-.8,.9,0),('extend',0,-1.5,1.1,0)]:
 m,d,q=setup(.0005);d.qpos[q]=[r,h,k,k-h,h-k];d.qpos[3:7]=[np.cos(pitch/2),0,np.sin(pitch/2),0];mj.mj_forward(m,d)
 for l in legs:
  g=m.geom(l+'_foot_collision_0').id;mesh=m.geom_dataid[g];a=m.mesh_vertadr[mesh];verts=m.mesh_vert[a:a+m.mesh_vertnum[mesh]]
  bottom=np.min(verts@d.geom_xmat[g].reshape(3,3)[2])+d.geom_xpos[g,2]
  pads.append(dict(pose=label,leg=l,vertical_offset_m=float(d.site(l+'_tip').xpos[2]-bottom),margin=float(m.geom_margin[g]),gap=float(m.geom_gap[g])))
(E/'pad.json').write_text(json.dumps(pads,indent=2))
