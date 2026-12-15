"""Two final R2 P2 regressions, using Dot's fixed independent witnesses."""
import csv,hashlib,json,runpy,shutil,sys,tempfile
from pathlib import Path
import numpy as np
from derive import root
from run import run
from plot_semantics import mask_diagnostics
E=root/'docs/CLASS_CTRL/G01_B_R2/evidence/final_patch'
out=Path(tempfile.mkdtemp(prefix='final-patch-',dir=root/'results'))
rows=list(csv.DictReader((E/'dot/chart-probe.csv').open()))
# Keep normal, stage0, stale source, absent KF and valid-fault test rows.
d={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
mask_diagnostics(d)
assert np.isfinite(d['height_est'][0]) and np.isnan(d['height_est'][1:5]).all()
assert rows[-1]['torque_valid']=='0' and np.isfinite(d['height_est'][-1])
# A fault after the estimator completed, with planning and allocation skipped.
r=dict(rows[0]);r.update(valid_stages=14,torque_valid=0,reason=2)
rows.append(r)
raw=out/'ticks0.csv'
with raw.open('w') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
(out/'manifest.json').write_text(json.dumps({'binary':'dw_sim'}))
h=hashlib.sha256(raw.read_bytes()).hexdigest()
# Observe real chart inputs. This catches any second blanket mask in report.py.
from matplotlib.axes import Axes
original=Axes.plot;seen={}
def witness(ax,*args,**kw):
 if len(args)==2 and len(args[0])==len(rows):
  label=kw.get('label')
  if label=='KF' and np.isclose(args[1][0],float(rows[0]['height_est'])):label='height_est'
  if label in ('height_est','fr_weight','sweeps','fr_touch'):
   seen[label]=np.asarray(args[1]).copy()
 return original(ax,*args,**kw)
Axes.plot=witness
sys.argv_save=sys.argv[:];sys.argv=[str(root/'tools/report.py'),str(out)]
try:runpy.run_path(sys.argv[0],run_name='__main__')
finally:Axes.plot=original;sys.argv=sys.argv_save
assert set(seen)=={'height_est','fr_weight','sweeps','fr_touch'}
assert np.isfinite(seen['height_est'][-2:]).all()
assert np.isfinite(seen['fr_touch'][-1])
assert np.isnan(seen['fr_weight'][-1]) and np.isnan(seen['sweeps'][-1])
for k in seen:assert np.isnan(seen[k][1:4]).all()
assert hashlib.sha256(raw.read_bytes()).hexdigest()==h
results={'plot':{k:[None if np.isnan(x) else float(x) for x in v] for k,v in seen.items()},'runs':{}}
# Reuse the actual independent .174 s attitude-fault window, without altering raw data.
import gzip
window_ticks={r['tick'] for r in csv.DictReader((E/'dot/window_attitude125.csv').open())}
with gzip.open(E/'dot/attitude125.csv.gz','rt') as f:
 rows=[r for r in csv.DictReader(f) if r['tick'] in window_ticks]
real_out=out/'attitude125';real_out.mkdir()
with (real_out/'ticks0.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
(real_out/'manifest.json').write_text(json.dumps({'binary':'dw_sim'}))
raw_hash=hashlib.sha256((real_out/'ticks0.csv').read_bytes()).hexdigest()
seen.clear();Axes.plot=witness
sys.argv=[str(root/'tools/report.py'),str(real_out)]
try:runpy.run_path(sys.argv[0],run_name='__main__')
finally:Axes.plot=original;sys.argv=sys.argv_save
idx=next(j for j,r in enumerate(rows) if abs(float(r['t'])-.174)<1e-9)
assert rows[idx]['torque_valid']=='0' and int(rows[idx]['valid_stages'])&8
assert np.isfinite(seen['height_est'][idx])
assert np.isnan(seen['sweeps'][idx]) and np.isnan(seen['fr_weight'][idx])
assert raw_hash==hashlib.sha256((real_out/'ticks0.csv').read_bytes()).hexdigest()
results['actual_window']={'t':.174,'height_rendered':float(seen['height_est'][idx]),'mask':rows[idx]['valid_stages'],'raw_sha256':raw_hash}
binary=Path(sys.argv[1]);executables=[binary]
if sys.argv[2]=='ON':executables.append(binary.with_name('dw_sim'))
for exe in executables:
 configs={}
 for name in ('all_dropped','publication_after_end'):
  cfg={k:float(v) for k,v in (line.split() for line in (E/'dot'/f'{name}.settings').read_text().splitlines())}
  configs[name]=cfg
 configs.update(normal=dict(duration=.012),invalid=dict(duration=.012,fault_mask=1,fault_us=2000,fault_end_us=10000),delay=dict(duration=.012,imu_delay=4000),drop=dict(duration=.012,drop_mask=1,drop_us=2000,drop_end_us=6000))
 for name,cfg in configs.items():
  p=run(exe,cfg,frozen=True)
  with (p/'imu0.csv').open() as f:table=list(csv.reader(f))
  assert len(table[0])==54 and all(len(r)==54 for r in table)
  if name in ('all_dropped','publication_after_end'):assert len(table)==1
  else:assert len(table)>1
  parsed=list(csv.DictReader((p/'imu0.csv').open()))
  if name=='invalid':assert any(r['valid']=='0' and r['post_w']=='nan' for r in parsed)
  if name=='normal':
   p2=run(exe,cfg,frozen=True)
   assert (p/'imu0.csv').read_bytes()==(p2/'imu0.csv').read_bytes()
  results['runs'][exe.name+'-'+name]=dict(path=str(p),width=54,samples=len(table)-1)
(out/'result.json').write_text(json.dumps(results,indent=2));print(out)
