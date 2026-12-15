"""Numerical sensitivity only. Does not write model or modify closed-loop settings."""
from run import *
src=(A/'pd/spectrum.py').read_text()
src=src[:src.index('   # Nonzero')]+src[src.index("with open('spectrum.csv'"):]
src=src[:src.index('poses=')]+"poses=[('cross',-.35,.15)]\n"+src[src.index('rows=[]'):]
src=src.replace('(1e-6,2.5e-7)','(1e-4,1e-5,2e-6,1e-6,5e-7,2.5e-7,1e-7)')
sys.argv=['spectrum.py',str(B/'simR1/mujoco_sim')]
for name in ['original','tight']:
 code=src.replace("'spectrum.csv'",repr(str(E/('sweep-'+name+'.csv'))))
 if name=='tight':code=code.replace('  m.eq_solref','  m.opt.tolerance=1e-13\n  m.eq_solref')
 exec(compile(code,'conditioning','exec'),{})
