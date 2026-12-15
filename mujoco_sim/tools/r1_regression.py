import subprocess,json
from pathlib import Path
import build_identity as bi
E=bi.ROOT/'docs/CLASS_CTRL/G01_B_R1/evidence'
result={}
for name,viewer,core in [('viewer','ON','ON'),('headless','OFF','ON'),('fixture','OFF','OFF')]:
 b=bi.build(viewer,core)
 with (E/(name+'-ctest.log')).open('w') as f:
  c=subprocess.run(['ctest','--test-dir',str(b),'--output-on-failure'],stdout=f,stderr=subprocess.STDOUT)
 result[name]=dict(build=str(b),exit=c.returncode)
 assert c.returncode==0,name
 if name=='viewer':(bi.ROOT/'build-current.txt').write_text(str(b))
(E/'regression.json').write_text(json.dumps(result,indent=2))
