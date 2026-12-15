import ctypes as C, json
from pathlib import Path
import mujoco as m
import numpy as n
lib=C.CDLL(str(Path('build/dw/model.so').resolve()))
r=C.byref(C.c_float.in_dll(lib,'dw_default_params'))
lib.dw_control_q.restype=C.c_bool
model=m.MjModel.from_xml_path(str(next(Path('../mujoco_sim/docs').rglob('v2dgg_floating.xml'))));d=m.MjData(model)
rows=[]
for leg,l in enumerate(['fr','rr','rl','fl']):
 js=[model.joint(l+'_'+j).id for j in ['roll','hip','knee_motor','knee_passive','rod_passive']]
 for delta in [-.5,-.3991,-.3491,-.2991,0,.8,1.6,2.7,2.743,2.793,2.8]:
  h=-1.4 if delta>1.6 else 0
  q=n.array([0,h,h+delta],'f')
  for j,v in zip(js,[0,h,h+delta,delta,-delta]):d.qpos[model.jnt_qposadr[j]]=v
  m.mj_forward(model,d)
  a,b=n.zeros((3,model.nv)),n.zeros((3,model.nv))
  m.mj_jacSite(model,d,a,None,model.site(l+'_shank_E').id);m.mj_jacSite(model,d,b,None,model.site(l+'_rod_E').id)
  block=(a-b)[:,model.jnt_dofadr[js[-2:]]];sv=n.linalg.svd(block,compute_uv=False)
  valid=bool(lib.dw_control_q(r,q.ctypes));assert not valid or sv[-1]>.001
  rows.append(dict(leg=l,delta=delta,control=valid,smin=float(sv[-1]),det=float(n.linalg.det(block[[0,2],:]))))
print(json.dumps(rows,indent=2))
