import csv,json,sys,shutil,tempfile,subprocess
from pathlib import Path
import numpy as np
from run import root,run as original_run
def run(*a,**kw):return original_run(*a,**kw,frozen=True)
from build_identity import require
from plot_semantics import mask_diagnostics
E=root/'docs/CLASS_CTRL/G01_B_R1/evidence'
b=Path((root/'build-current.txt').read_text().strip())
results={}
for mu in (.3,.8,1.1):
 for tc in (.005,.02,.04):
  p=run(b/'dw_fixture',dict(duration=.12,friction=mu,contact_time=tc))
  r=np.genfromtxt(p/'ticks0.csv',names=True,delimiter=',')
  for l in ('fr','rr','rl','fl'):
   actual=r[l+'_contact_mu'];valid=np.isfinite(actual);assert valid.any()
   np.testing.assert_allclose(actual[valid],mu)
   np.testing.assert_allclose(r[l+'_contact_time'][valid],tc)
  results[f'contact-{mu}-{tc}']=str(p)
for window in (4000,30000):
 for delay in (0,4000,5000,20000,22000):
  p=run(b/'dw_sim',dict(duration=.08,platform_motor_window=window,motor_delay=delay,commands=[[40000,1,0,.36,0,0]]))
  r=np.genfromtxt(p/'ticks0.csv',names=True,delimiter=',')
  last=r[-1];age=last['t']*1e6-last['motor_us']
  assert bool(int(last['platform_reason'])&16)==(age>window)
  if window==30000 and delay==5000:assert last['permit']==1
  if window==30000 and delay==22000:assert int(last['reason'])&4
  results[f'latency-{window}-{delay}']=dict(run=str(p),age=age,platform=last['platform_reason'],core=last['reason'])
for drop in (False,True):
 cfg=dict(duration=.08,commands=[[20000,1,0,.36,0,0]])
 cfg.update(**({'drop_mask':2,'drop_us':30000,'drop_end_us':50000} if drop else {'fault_mask':2,'fault_us':30000,'fault_end_us':50000}))
 p=run(b/'dw_sim',cfg);r=np.genfromtxt(p/'ticks0.csv',names=True,delimiter=',')
 at=r[18]
 assert bool(at['motor_ok'])==drop
 assert (int(at['platform_reason'])&16 if drop else int(at['platform_reason'])&4)
 assert r[-1]['motor_ok']==1
 results['drop' if drop else 'invalid']=str(p)
# Deliberately stale contact diagnostics, fresh but zero speed, no cadence.
d=dict(t=np.array([0,.002,.004]),tick=np.arange(3),epoch=np.ones(3),diag_tick=np.array([0,1,1]),diag_epoch=np.ones(3),diag_us=np.array([0,2000,2000]),valid_stages=np.array([126,126,0]),torque_valid=np.array([1,1,0]),hz=np.array([2.,0,2]),accepted_vx=np.array([0.,.2,.2]))
for l in ('fr','rr','rl','fl'):
 for k in ('touch','load','static'):
  for s,v in [('',np.ones(3)),('_ok',np.ones(3)),('_confidence',np.ones(3)),('_us',np.array([0,2000,2000]))]:d[l+'_'+k+s]=v
mask_diagnostics(d)
stride=np.divide(d['accepted_vx'],d['hz'],out=np.full(3,np.nan),where=d['hz']>0)
assert stride[0]==0 and np.isnan(stride[1:]).all()
assert np.isnan(d['fr_touch'][-1])
results['plot_assertions']='passed'
p=run(b/'dw_sim',dict(duration=5,commands=[[20000,1,0,.36,0,0]]),plot=True)
p2=run(b/'dw_sim',dict(duration=5,commands=[[20000,1,0,.36,0,0]]))
from compare import compare
compare(p,p2)
results['repeat']=[str(p),str(p2)]
subprocess.run([sys.executable,root/'tools/render.py',p],check=True)
(E/'verification.json').write_text(json.dumps(results,indent=2))
