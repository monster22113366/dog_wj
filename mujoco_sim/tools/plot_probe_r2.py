"""Dot actual-chart witness, with corrected expected behavior."""
import sys,runpy,json
from pathlib import Path
import numpy as np
from matplotlib.axes import Axes
original=Axes.plot
seen=[]
def witness(self,*args,**kw):
 if len(args)==2 and kw.get('label') in ('fr_weight','sweeps'):
  x,y=map(np.asarray,args);indices=np.flatnonzero(abs(x-3.2)<1e-9)
  if len(indices):seen.append((kw['label'],bool(np.isnan(y[indices[0]]))))
 return original(self,*args,**kw)
Axes.plot=witness
out=Path(sys.argv[1]);sys.argv=[str(Path(__file__).with_name('report.py')),str(out)]
runpy.run_path(sys.argv[0],run_name='__main__')
assert {x[0] for x in seen}=={'fr_weight','sweeps'},seen
assert all(x[1] for x in seen),seen
(out/'plot-witness.json').write_text(json.dumps(seen))
