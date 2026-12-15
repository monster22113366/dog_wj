"""Frozen B IMU replay, truth columns used exclusively for offline comparison."""
import csv,json,math,hashlib,sys
from pathlib import Path
import numpy as np
import test_eskf as E
out=Path('docs/CLASS_CTRL/G01_A_R1/evidence/imu');out.mkdir(parents=True,exist_ok=True)
lib=E.setup(out/'replay.so');cfg=E.Config.in_dll(lib,'eskf_default')
def distance(a,b):
 a=np.array(a);b=np.array(b);v=abs(float(a@b))/np.linalg.norm(a)/np.linalg.norm(b)
 return math.degrees(2*math.acos(np.clip(v,-1,1)))
summary={}
for step in [1000,500,250,125]:
 src=Path('../mujoco_sim/docs/CLASS_CTRL/G01_B_R1/evidence')/f'imu-{step}.csv'
 if not src.exists():continue
 rows=list(csv.DictReader(src.open()));f=E.Filter();lib.eskf_reset(f,cfg);lib.eskf_start(f,E.V3(0,0,E.G),E.V3(0,0,0))
 only=E.Filter();lib.eskf_reset(only,cfg);lib.eskf_start(only,E.V3(0,0,E.G),E.V3(0,0,0))
 prior_time=None;data=[];maxdiff=0
 for r in rows:
  if not int(r['valid']):continue
  t=int(r['sampled_us']);prior=list(f.q);gyro=E.V3(*(float(r[k]) for k in ['gx','gy','gz']));acc=E.V3(*(float(r[k]) for k in ['ax','ay','az']))
  if prior_time is not None:
   assert lib.eskf_predict(f,gyro,(t-prior_time)*1e-6)
   assert lib.eskf_predict(only,gyro,(t-prior_time)*1e-6)
   pred=list(f.q);lib.eskf_accel(f,acc)
  else:pred=list(f.q)
  post=list(f.q);prior_time=t;recorded=[float(r['post_'+x]) for x in ['w','x','y','z']]
  maxdiff=max(maxdiff,max(abs(x-y) for x,y in zip(post,recorded)))
  norm=float(np.linalg.norm(list(acc)));truth=[float(r['true_'+x]) for x in ['w','x','y','z']]
  data.append(dict(gyro_only_truth_error_deg=distance(list(only.q),truth),us=t,gyro_deg=distance(prior,pred),correction_deg=distance(pred,post),truth_error_deg=distance(post,truth),norm=norm,mag_error=abs(norm/E.G-1),innovation=f.innovation,nis=f.nis,scale=f.r_scale,update=f.update,P0=f.P[0][0],P1=f.P[1][1],P2=f.P[2][2]))
 assert maxdiff<2e-6,(step,maxdiff)
 with (out/f'replay-{step}.csv').open('w') as file:
  w=csv.DictWriter(file,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
 worst=max(data,key=lambda x:x['correction_deg']);summary[step]=dict(source=str(src),source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),samples=len(data),max_quaternion_abs_error=maxdiff,max_correction=worst)
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
