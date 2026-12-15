"""Run the three frozen-identity iteration entry points and collect first failures."""
from pathlib import Path
import csv,json
from build_identity import ROOT,require
from run import run
b=Path((ROOT/'build-current.txt').read_text().strip());identity=require(b/'dw_sim',frozen=True)
results={'identity_sha256':identity['binaries']['dw_sim'],'cases':{}}
for name in ('stand','iteration_fold','iteration_attitude','iteration_trot'):
 cfg=json.loads((ROOT/'config'/f'{name}.json').read_text())
 p=run(b/'dw_sim',cfg,frozen=True)
 with (p/'ticks0.csv').open() as f:r=list(csv.DictReader(f))
 first=next((x for x in r if int(x['reason'])),None)
 result=dict(run=str(p),first_reason=None if first is None else {k:first[k] for k in ('t','reason','stage')},final_z=r[-1]['pos_z'],support_ticks=sum(x['stage']=='2' and x['torque_valid']=='1' for x in r))
 if name=='iteration_trot':
  last=None;event=None
  for x in r:
   if last is not None and float(x['t'])>=3.5 and x['mode']=='2' and float(last['rr_static_confidence'])>.2 and float(x['rr_static_confidence'])<=.2:
    event={k:x[k] for k in ('t','rr_static_confidence','rr_contact','rr_slip','rr_static_velocity_used_W_x','rr_static_velocity_used_W_y','rr_static_velocity_used_W_z','rr_fk_true_velocity_W_x','rr_fk_true_velocity_W_y','rr_fk_true_velocity_W_z','rr_closure_norm')};break
   last=x
  result['rr_static_drop']=event
 results['cases'][name]=result
(ROOT/'docs/CLASS_CTRL/G01_B_R2/evidence/iteration.json').write_text(json.dumps(results,indent=2))
