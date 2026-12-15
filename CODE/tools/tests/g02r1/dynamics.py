"""Nonlinear verification of the isolated PD channel. No policy input from truth."""
from run import *
import numpy as np,mujoco as mj
from itertools import product
with (E/'impulse.csv').open('w') as f:
 w=csv.writer(f);w.writerow('pose step_us lag_us axis sign first_rads peak_rads final20_rads peak_Nm'.split())
 for (pose,h,k),step in product([('low',0,0),('mid',-.5,.3),('near',-1,.6),('cross',-.35,.15)],[1000,500,250,125]):
  m=mj.MjModel.from_xml_path(str(B/'simR1/mujoco_sim/models/flat.xml'))
  cfg=json.loads((B/'simR1/mujoco_sim/config/default.json').read_text())
  m.opt.timestep=step*1e-6
  for field in ('iterations','tolerance','integrator'):setattr(m.opt,field,cfg[field])
  m.eq_solref[:,0]=cfg['eq_time'];m.eq_solimp[:,0]=cfg['eq_imp']
  legs=('fr','rr','rl','fl');names=('roll','hip','knee_motor','knee_passive','rod_passive')
  ids=np.array([[m.joint(l+'_'+j).id for j in names] for l in legs])
  qi=m.jnt_qposadr[ids];vi=m.jnt_dofadr[ids];u=[m.actuator(l+'_'+j+'_actuator').id for l in legs for j in names[:3]]
  for lag,axis,sign in product([0,1,2],range(3),[-1,1]):
   d=mj.MjData(m);d.qpos[2]=1.;d.qpos[qi]=[0,h,k,k-h,h-k];ref=d.qpos[qi[:,:3]]
   d.qvel[vi[0]]=np.array([[1,0,0,0,0],[0,1,0,-1,1],[0,0,1,1,-1]])[axis]*sign*.1
   trace=[];queue=[np.zeros((4,3))]*lag;peak=0
   for j in range(80):
    q=d.qpos[qi[:,:3]];v=d.qvel[vi[:,:3]]
    x=np.clip((q[:,2]-q[:,1]-.2)/.6,0,1)
    tau=np.array([48+0*x,48+0*x,24+24*x]).T*(ref-q)-np.array([.8+1.2*x,1.2+.8*x,.07+.25*x]).T*v
    queue.append(tau);d.ctrl[u]=np.clip(queue.pop(0).ravel(),-20,20)
    peak=max(peak,max(abs(d.ctrl[u])))
    for _ in range(2000//step):mj.mj_step(m,d);assert d.ncon==0
    trace.append(np.linalg.norm(d.qvel[vi[:,:3]]))
   w.writerow([pose,step,lag*2000,axis,sign,trace[0],max(trace),max(trace[-20:]),peak])
