from run import *
from itertools import product
def loop(args):
 name,case,step,age=args
 d=B/('sim'+name);sim=d/'mujoco_sim'; dest=d/f'{case}_{step}_{age}'
 dest.mkdir(exist_ok=True)
 cfg=json.loads((sim/'config/default.json').read_text())
 if case in ('lowLong','attitude','push','rr','near','midLong'):
  for f in ('settings','script'):shutil.copy2(D/'Batch01'/f'{case}_BASELINE_{step}'/f,dest/f)
 else:
  cmds=[[20000,1,0,.36,0,0]]
  if case=='lower':cmds.append([3500000,0,0,.36,0,0])
  if case=='walk':cmds.append([3000000,2,0,.36,0,0])
  cfg.update(dict(low=dict(hip=0,knee=0,z=.12),mid=dict(hip=-.5,knee=.3,z=.28429935)).get(case,{}))
  cfg.update(step_us=step,motor_delay=age,duration={'long':23.02,'walk':4.,'lower':5.5}.get(case,2.2))
  (dest/'settings').write_text(''.join(f'{k} {v}\n' for k,v in cfg.items() if k!='commands'))
  (dest/'script').write_text(''.join(' '.join(map(str,r))+'\n' for r in cmds))
 with (dest/'run.log').open('w') as log:sp.run([d/'bin/dw_sim',dest],cwd=sim,check=True,stdout=log,stderr=sp.STDOUT)
 assert '90bc997a73efc90624a120f63eccd67441dfc6c705cd537357508f44757880ba' in (dest/'runtime.json').read_text()
 print(name,dest.name,flush=True)
if __name__=='__main__':
 cases=[(n,k,500,0) for n in sys.argv[1:] for k in ['near','push','rr','long','lower','walk','midLong']]
 cases+=list(product(sys.argv[1:],['lowLong','attitude'],[1000,500,250,125],[0]))
 cases+=list(product([n for n in sys.argv[1:] if n!='G01'],['low','mid','stand'],[1000,500,250,125],[0,2000,4000]))
 with cf.ThreadPoolExecutor(5) as pool:list(pool.map(loop,cases))
