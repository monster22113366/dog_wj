"""Re-run Batch01 tools with private build/output paths and current libraries."""
from run import *
import os
old=T.parent/'g02'
S=B/'G01'
def run(n,edits=()):
 src=old/(n+'.py')
 text=src.read_text().replace('from sim import *','')
 for a,b in edits:
  assert a in text,a
  text=text.replace(a,b)
 print(n,flush=True)
 exec(compile(text,str(src),'exec'),dict(globals(),__file__=str(src)))
for name in ['simG01','simR1','simBatch01']:
 (E/name).mkdir(exist_ok=True)
for k,case in [('fine','attitude_250_0'),('fine125','attitude_125_0'),('near','near_500_0'),('rr','rr_500_0')]:
 d=B/'simG01'/k;d.mkdir(exist_ok=True)
 for f in (['ticks0.csv'] if k=='rr' else ['imu0.csv']):
  shutil.copy2(B/'simG01'/case/f,d/f)
sys.argv=['attitude','simG01','simBatch01','simR1']
run('legs',[("B/'base/","B/'simG01/"),("['base','A03','A04','all']","sys.argv[1:]"),("name=='all'","name=='simR1'")])
run('attitude',[("B/'base","B/'simG01"),("name=='base'","name=='simG01'")])
run('cross',[("['base','all']","sys.argv[1:]")])
A=P('../../dog_wj-archives/dog_wj_20261213_CLASS_CTRL_G02_Investigation').resolve()
run('direct')
run('modes')
run('timing',[("['base','all']","sys.argv[1:]"),("n=='all'","n=='simR1'"),("'low' if case.startswith('motor') else 'fine'","'lowLong_500_0' if case.startswith('motor') else 'attitude_250_0'")])
