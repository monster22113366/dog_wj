"""Read the independently frozen B consumer, build/run only in CODE/build."""
from pathlib import Path
import argparse,csv,gzip,hashlib,json,os,shutil,subprocess,time
P=argparse.ArgumentParser();P.add_argument('--audit',type=Path,required=True);P.add_argument('--out',type=Path,required=True);a=P.parse_args()
root=Path(__file__).resolve().parents[2];os.chdir(root);out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
frozen=a.audit.resolve()/'evidence/source/mujoco_sim';work=out/'workspace';sim=work/'mujoco_sim'
for d in ['src','include','models','config','tests']:shutil.copytree(frozen/d,sim/d)
shutil.copy2(frozen/'CMakeLists.txt',sim/'CMakeLists.txt')
(sim/'docs').mkdir();(sim/'docs/rc_map_robot_20261104_144216').symlink_to((root.parent/'mujoco_sim/docs/rc_map_robot_20261104_144216').resolve(),target_is_directory=True)
component=work/'CODE/USER/Component';component.parent.mkdir(parents=True);component.symlink_to((root/'USER/Component').resolve(),target_is_directory=True)
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def runlog(name,cmd):
 with (out/(name+'.log')).open('w')as f:subprocess.run(list(map(str,cmd)),check=True,stdout=f,stderr=subprocess.STDOUT)
runlog('configure',['cmake','-S',sim,'-B',out/'build','-G','Ninja','-DCMAKE_BUILD_TYPE=Release','-DVIEWER=OFF'])
runlog('build',['cmake','--build',out/'build','--target','dw_sim','-j6'])
binary=out/'build/dw_sim';summary={}
for case,where in [('stand5','raw/stand'),('stand20','extended/stand_sustained_20s')]:
 d=out/case;d.mkdir();src=a.audit/'evidence/joint'/where
 for f in ['settings','script']:shutil.copy2(src/f,d/f)
 with (d/'run.log').open('w')as log:
  proc=subprocess.Popen([str(binary),str(d)],cwd=sim,stdout=log,stderr=subprocess.STDOUT)
  maps=[]
  while proc.poll() is None:
   try:maps=[line.split()[-1]for line in Path(f'/proc/{proc.pid}/maps').read_text().splitlines() if 'libmujoco' in line]
   except FileNotFoundError:pass
   if maps:break
   time.sleep(.01)
  assert proc.wait()==0
 assert maps,'No actual MuJoCo load observed'
 loaded={p:digest(Path(p)) for p in set(maps)}
 rows=list(csv.DictReader((d/'ticks0.csv').open()));support=[r for r in rows if int(r['stage'])==2]
 faults=[r for r in rows if float(r['t'])>.02 and int(r['health'])==2]
 assert not faults and support,(case,faults[:1])
 assert float(rows[-1]['pos_z'])>.35
 assert abs(float(support[0]['t'])-3.006)<.003
 if case=='stand20':assert len(support)>8400
 summary[case]=dict(rows=len(rows),first_support_s=float(support[0]['t']),support_ticks=len(support),final_height=float(rows[-1]['pos_z']),height_after_4s=[min(float(r['pos_z']) for r in rows if float(r['t'])>=4),max(float(r['pos_z']) for r in rows if float(r['t'])>=4)],faults=len(faults),actual_loaded_mujoco_sha256=loaded,binary_sha256=digest(binary),settings_sha256=digest(d/'settings'),script_sha256=digest(d/'script'))
 for f in ['ticks0.csv','imu0.csv']:
  if (d/f).exists():
   with gzip.GzipFile(filename=str(d/f)+'.gz',mode='wb',mtime=0)as z:z.write((d/f).read_bytes())
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
(out/'B_FROZEN_SHA256SUMS').write_text(''.join(digest(p)+'  '+str(p.relative_to(sim))+'\n' for p in sorted(sim.rglob('*')) if p.is_file() and 'docs' not in p.relative_to(sim).parts))
print(json.dumps(summary,indent=2))
