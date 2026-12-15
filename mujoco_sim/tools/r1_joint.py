from pathlib import Path
import csv,json
from run import root,run as original
b=Path((root/'build-current.txt').read_text().strip())
def run(c):return original(b/'dw_sim',c,frozen=True)
def status(p):
 with (p/'ticks0.csv').open() as f:r=list(csv.DictReader(f))
 return dict(run=str(p),support_ticks=sum(x['stage']=='2' and x['torque_valid']=='1' for x in r),walk_ticks=sum(x['stage']=='3' and x['torque_valid']=='1' for x in r),first_reason=next(({k:x[k] for k in ('t','reason','stage','transfer')} for x in r if x['reason']!='0'),None),last_z=r[-1]['pos_z'])
a=run(dict(duration=5,commands=[[20000,1,0,.36,0,0]]));result={'near_stand':status(a)}
result['low']=status(run(dict(duration=4,z=.12,hip=0,knee=0,commands=[[20000,1,0,.36,0,0]])))
if result['near_stand']['support_ticks']>=500 and not result['near_stand']['first_reason']:
 result['height_lower']=status(run(dict(duration=10,commands=[[20000,1,0,.36,0,0],[5000000,1,0,.38,0,0],[7000000,0,0,.36,0,0]])))
 result['trot']=status(run(dict(duration=8,commands=[[20000,1,0,.36,0,0],[5000000,2,0,.36,0,0],[7000000,1,0,.36,0,0]])))
 if result['trot']['walk_ticks'] and not result['trot']['first_reason']:
  result['forward']=status(run(dict(duration=8,commands=[[20000,1,0,.36,0,0],[5000000,2,.1,.36,0,0]])))
(root/'docs/CLASS_CTRL/G01_B_R1/evidence/joint.json').write_text(json.dumps(result,indent=2))
