from pathlib import Path
import json,tarfile,gzip,shutil,hashlib
from derive import root
E=root/'docs/CLASS_CTRL/G01_B_R1/evidence'
paths=set()
v=json.loads((E/'verification.json').read_text())
for x in v.values():
 if isinstance(x,str) and x.startswith(str(root/'results')):paths.add(x)
 if isinstance(x,list):paths.update(x)
 if isinstance(x,dict) and 'run' in x:paths.add(x['run'])
j=json.loads((E/'joint.json').read_text());paths.update(x['run'] for x in j.values())
n=json.loads((E/'numerical.json').read_text());paths.add(n['source_run']);paths.update(x['run'] for x in n['closed_loop'])
builds=set()
for name in sorted(paths):
 p=Path(name);m=json.loads((p/'manifest.json').read_text());commands=m['build_identity']['configure'];builds.add(commands[commands.index('-B')+1])
 dest=E/'raw'/p.name;dest.mkdir(parents=True,exist_ok=True)
 for f in p.iterdir():
  if f.suffix=='.csv':
   with f.open('rb') as a,gzip.open(dest/(f.name+'.gz'),'wb') as b:shutil.copyfileobj(a,b)
  elif f.suffix in ('.json','.txt','.bin','.log') or f.name in ('settings','script'):
   shutil.copyfile(f,dest/f.name)
for b in builds:
 p=Path(b);dest=E/'builds'/p.parent.name;dest.mkdir(parents=True,exist_ok=True)
 with tarfile.open(dest/'source.tar.gz','w:gz') as tf:tf.add(p.parent/'source',arcname='source')
 for name in ('build_identity.json','compile_commands.json','CMakeCache.txt','build.ninja','dw_sim','dw_fixture','domain_test','core_probe'):
  if (p/name).exists():shutil.copyfile(p/name,dest/name)
 shutil.copyfile(p.parent/'build.log',dest/'build.log')
shutil.copyfile(root/'results/audit.json',E/'control-domain.json')
for name in ('r1study.log','r1verify.log','provenance-test.log'):
 shutil.copyfile(root/'results'/name,E/name)
shutil.copyfile(root/'tools/provenance_test.py',E/'provenance_test.py')
shutil.copyfile(root/'tests/domain.cpp',E/'domain.cpp')
with (E/'SHA256SUMS').open('w') as f:
 for p in sorted(E.rglob('*')):
  if p.is_file() and p.name!='SHA256SUMS':f.write(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(E))+'\n')
