"""Negative cases edit a private test copy, never CODE."""
import tempfile,json,shutil
from pathlib import Path
import build_identity as bi
root=bi.ROOT
base=Path(tempfile.mkdtemp(prefix='provenance-test-',dir=root/'results'))
sim=base/'mujoco_sim';sim.mkdir()
for p in bi.inputs():
 out=(sim/p).resolve();out.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(root/p,out)
bi.ROOT=sim;(sim/'build-identities').mkdir()
b=bi.build('OFF','ON');bi.require(b/'dw_sim')
results={'unchanged':'accepted'}
for label,name in [('B','src/main.cpp'),('core','../CODE/USER/Component/control_core/src/control.c'),('params','../CODE/USER/Component/control_core/src/control.c'),('eskf','../CODE/USER/Component/eskf/eskf.c')]:
 p=sim/name;old=p.read_bytes();p.write_bytes(old+b'\n/* negative case */\n')
 try:bi.require(b/'dw_sim');raise AssertionError('mismatch accepted')
 except RuntimeError:results[label]='rejected'
 p.write_bytes(old)
p=b/'dw_sim';old=p.read_bytes();p.write_bytes(old+b'x')
try:bi.require(p);raise AssertionError('replacement accepted')
except RuntimeError:results['binary']='rejected'
p.write_bytes(old);bi.require(p)
# Force a live source change between configure and actual compiler invocation.
original=bi.subprocess.run
count=0
def changing(*a,**kw):
 global count
 result=original(*a,**kw);count+=1
 if count==1:
  p=sim/'src/main.cpp';p.write_text(p.read_text()+'\n// changed during build\n')
 return result
bi.subprocess.run=changing
try:bi.build('OFF','ON');raise AssertionError('mixed build accepted')
except RuntimeError:results['during_build']='quarantined'
bi.subprocess.run=original
new=bi.build('OFF','ON');bi.require(new/'dw_sim');results['rebuild']='accepted'
(root/'docs/CLASS_CTRL/G01_B_R1/evidence/provenance_tests.json').write_text(json.dumps(results,indent=2))
