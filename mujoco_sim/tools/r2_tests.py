"""Correct-behavior assertions using Dot's loader, 22-row and stale-plot scenarios."""
import csv,json,os,shutil,subprocess,sys,tempfile
from pathlib import Path
import numpy as np
from run import root,run
from build_identity import require
from plot_semantics import mask_diagnostics
binary=Path(sys.argv[1]);core=sys.argv[2]=='ON'
out=Path(tempfile.mkdtemp(prefix='r2-tests-',dir=root/'results'));results={}
identity=require(binary,frozen=True)
# Dot actual-loader witness: same release/ABI, a harmless trailing marker changes SHA.
lib=Path(identity['runtime']['path']);alt=out/'alternative';alt.mkdir();copy=alt/lib.name
shutil.copyfile(lib,copy)
with copy.open('ab') as f:f.write(b'\nDot actual-loader trailing identity witness\n')
env=dict(os.environ,LD_LIBRARY_PATH=str(alt),LD_DEBUG='libs')
p=subprocess.run([binary,'--runtime-identity'],env=env,capture_output=True,text=True)
assert p.returncode!=0 and 'unauthorized loaded MuJoCo' in p.stderr
assert str(copy) in p.stderr
(out/'actual-loader.log').write_text(p.stderr)
results['actual_loader']=dict(result='rejected same-ABI replacement before simulation',expected=identity['runtime'],alternative_sha256=__import__('hashlib').sha256(copy.read_bytes()).hexdigest())

def execute(cfg,exe=binary):
 p=run(exe,cfg,frozen=True)
 with (p/'imu0.csv').open() as f:
  rows=list(csv.reader(f));width=len(rows[0]);assert all(len(row)==width for row in rows),p
 with (p/'imu0.csv').open() as f:r=list(csv.DictReader(f))
 assert len(set(rows[0]))==width
 for row in r:
  assert int(row['capture_us'])==int(row['sampled_us'])
  assert int(row['published_us'])>=int(row['capture_us'])
  if row['valid']=='0':
   assert np.isnan(float(row['eskf_consume_us']))
   assert all(np.isnan(float(row['predict_'+x])) and np.isnan(float(row['post_'+x])) for x in 'wxyz')
  for x in 'xyz':
   np.testing.assert_allclose(float(row['capture_inertial_a_W_'+x]),float(row['capture_specific_W_'+x])+float(row['gravity_W_'+x]),atol=1e-7)
 return p,r,width
base=dict(duration=.12)
for name,cfg in [('normal',{}),('invalid',dict(fault_mask=1,fault_us=60000,fault_end_us=82000)),('drop',dict(drop_mask=1,drop_us=60000,drop_end_us=82000)),('delay',dict(imu_delay=6000,platform_imu_window=30000))]:
 p,r,width=execute(base|cfg)
 invalid=[x for x in r if x['valid']=='0'];assert len(invalid)==(22 if name=='invalid' else 0)
 if name=='drop':assert not any(60000<=int(x['capture_us'])<82000 for x in r)
 results[name]=dict(run=str(p),columns=width,rows=len(r),invalid=len(invalid))
# Exact capture-time truth test, using the same zero-torque plant under delayed publication.
p,r,width=execute(dict(duration=.4,roll=.15,imu_us=2000,imu_delay=6000,platform_imu_window=30000,push_us=0,push_end_us=80000,fy=50))
with (p/'ticks0.csv').open() as f:ticks={round(float(x['t'])*1e6):x for x in csv.DictReader(f)}
errors=[]
for row in r:
 sample=int(row['capture_us']);pub=int(row['published_us']);q=np.array([float(row['capture_q_WB_'+x]) for x in 'wxyz'])
 reference=np.array([float(ticks[sample]['quat'+str(j)]) for j in range(4)])
 np.testing.assert_allclose(q,reference,atol=1e-12)
 if pub in ticks:
  now=np.array([float(ticks[pub]['quat'+str(j)]) for j in range(4)])
  errors.append(min(np.linalg.norm(q-now),np.linalg.norm(q+now)))
assert max(errors)>.001
results['capture_truth']=dict(run=str(p),max_publish_difference=max(errors))
if core:
 exe=binary.with_name('dw_sim');p,r,width=execute(dict(duration=3.7,commands=[[20000,1,0,.36,0,0],[3200000,1,0,.36,0,1]]),exe)
 with (p/'ticks0.csv').open() as f:rows=list(csv.DictReader(f))
 data={k:np.array([float(row[k]) for row in rows]) for k in rows[0]}
 original={k:v.copy() for k,v in data.items()};mask_diagnostics(data)
 for key in ('fr_weight','sweeps','transfer','guard_distance','fr_roll_ref'):
  assert np.isnan(data[key][1600:]).all(),key
 assert np.isfinite(data['fr_weight'][1500])
 # Source identity mismatch and stage0 must suppress even nonzero stale values.
 wrong={k:v.copy() for k,v in original.items()};wrong['diag_epoch'][1500]+=1
 mask_diagnostics(wrong);assert np.isnan(wrong['sweeps'][1500])
 off={k:v.copy() for k,v in original.items()};off['stage'][:]=0;off['valid_stages'][:]=126
 mask_diagnostics(off);assert np.isnan(off['fr_weight']).all() and np.isnan(off['sweeps']).all()
 required='guard_distance guard_arm guard_reason rise_error rise_load_error rise_speed rise_height_error fr_roll_ref fr_roll_speed_ref rr_static_velocity_used_W_x'.split()
 assert all(k in rows[0] for k in required)
 subprocess.run([sys.executable,root/'tools/plot_probe_r2.py',p],check=True)
 assert (p/'analysis.pdf').stat().st_size>10000
 results['diagnostic_and_plot']=dict(run=str(p),mask='passed')
(out/'result.json').write_text(json.dumps(results,indent=2));print(out)
