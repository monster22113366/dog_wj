from run import *
from collections import Counter
prefix='r2-g02r1-closure'
def table(path,rows):
 with path.open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
old=E.parents[1]/'G02_BATCH01_A/evidence'
logs=E/'offline-logs'
stats=[]
for label,folder in [('Batch01',old),('R1',E)]:
 for k,rec in json.loads((folder/'offline.json').read_text())['builds'].items():
  if label=='R1':
   d=P('build/'+prefix+'-'+k)
   assert sha(d/'dog_wj.elf')==rec['elf_sha256']
   with gzip.open(logs/(k+'.map.gz'),'wb') as f:f.write((d/'dog_wj.map').read_bytes())
   (logs/(k+'.stack')).write_text(''.join(f.read_text()for f in sorted(d.rglob('*.su'))))
  sec=rec['sections']
  stack={s.split('\t')[0].split(':')[-1]:s.split('\t')[1] for s in (folder/'offline-logs'/(k+'.stack')).read_text().splitlines() if '\t' in s}
  row=dict(core=label,profile=k,flash=rec['flash_span'],**{name:sec['.'+name][0] for name in ['data','bss','dtcm_bss','dma_buffer','rtt_buffer']},**{n:stack.get(n,'inline') for n in ['estimate','eskf_predict','eskf_accel','actuate','contact_qp','control_step','run']})
  stats.append(row)
table(E/'resources.csv',stats)
inputs=[]
for owner in ['Batch01','G01']:
 for case in ['near','push','rr']:
  p=D/'observability'/(owner+'_'+case)/'observations.csv.gz'
  f=D/owner/(case+'_BASELINE_500')/'ticks0.csv.gz'
  count=0
  with gzip.open(p,'rt') as a,gzip.open(f,'rt') as b:
   for x,y in zip(csv.DictReader(a),csv.DictReader(b),strict=True):
    assert len(x)==74
    for col,v in x.items():
     if col=='us':assert int(v)==int(y['tick'])*2000
     else:assert float(v)==float(y[col]),(owner,case,col,v,y[col])
    count+=1
  inputs.append(dict(owner=owner,case=case,n=count,columns=74,ticks=sha(f),observations=sha(p),contacts=sha(f.parent/'contacts_ticks0.csv.gz')))
table(E/'inputs.csv',inputs)
for name in ('Batch01','R1'):
 for f in (B/('est'+name)/'raw').glob('initial_error_45deg_mag_5pct-new.csv.gz'):
  shutil.copyfile(f,E/(name+'-45deg.csv.gz'))
with (E/'core.diff').open('w') as patch:
 for path in ['USER/Component/control_core/include/dw_ctrl.h','USER/Component/control_core/src/estimate.c','USER/Component/control_core/src/control.c','USER/Component/eskf/eskf.h','USER/Component/eskf/eskf.c','USER/APP/attitude/app_attitude.c','USER/APP/attitude/app_attitude.h','USER/APP/motor/app_motor.c']:
  assert sp.run(['diff','-u','--label','Batch01/'+path,'--label','R1/'+path,B/'A_Batch01/CODE'/path,path],stdout=patch).returncode==1
print('PASS frozen owner inputs, ARM and production delta')
