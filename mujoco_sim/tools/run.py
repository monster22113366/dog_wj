import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from derive import root, source, target, derive


def git(*args):
    if not (root.parent/'.git').exists():
        return 'isolated snapshot' if args[0]=='status' else None
    return subprocess.check_output(['git' , '--no-optional-locks', *args], cwd=root, text=True).strip()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def settings(changes, fixture):
    cfg = json.loads((root/'config/default.json').read_text())
    if changes.keys()-cfg.keys():
        raise ValueError(changes.keys()-cfg.keys())
    cfg.update(changes)
    for k, v in cfg.items():
        if k == 'commands':
            continue
        if type(v) not in (float,int) or not math.isfinite(v):
            raise ValueError(k)
        if k.endswith(('_us','_delay')) or k in ('axis','iterations','viewer','paused','prealign','seed','fault_mask'):
            if int(v)!=v or not (-1 if k=='axis' else 0)<=v<=2**31-1:
                raise ValueError(k)
            cfg[k]=int(v)
        if k.endswith('_noise') and v<0:
            raise ValueError(k)
    if any(cfg[k] not in (0,1) for k in ['viewer','paused','prealign']):
        raise ValueError('flags must be 0 or 1')
    step=cfg['step_us']
    ticks=cfg['duration']*500
    if not step or 2000%step or ticks<1 or abs(ticks-round(ticks))>1e-7:
        raise ValueError('duration or step')
    for k in ['motor_us','imu_us','motor_delay','imu_delay','push_us','push_end_us','fault_us','fault_end_us','pulse_us']:
        if cfg[k]%step or (k in ['imu_us','motor_us'] and not cfg[k]):
            raise ValueError(k)
    if min(cfg[k] for k in ['iterations','speed','distance','contact_time','friction'])<=0:
        raise ValueError('positive parameters required')
    if cfg['axis']>11 or cfg['fault_mask']>3 or (not fixture and cfg['torque']):
        raise ValueError('fixture or fault settings')
    for k in ('core_mu','core_cadence','core_limit'):
        if cfg[k]<0 or (fixture and cfg[k]):
            raise ValueError(k)
    last=-1
    for t,mode,v,h,y,a in cfg['commands']:
        if not all(type(z) in (float,int) and math.isfinite(z) for z in [v,h,y]) or type(t)!=int or t%2000 or t<=last or t>=round(ticks)*2000 or type(mode)!=int or mode not in (0,1,2) or type(a)!=int or a not in (0,1,2):
            raise ValueError('invalid command')
        last=t
    return cfg


def run(binary,changes,plot=False,frozen=False):
    from build_identity import require
    binary=Path(binary).resolve()
    identity=require(binary,frozen=frozen)
    fixture=binary.name=='dw_fixture'
    cfg=settings(changes,fixture)
    if target.read_text()!=derive():
        raise ValueError('derived model drift')
    (root/'results').mkdir(exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix=time.strftime('%Y%m%d-%H%M%S-')+binary.name+'-',dir=root/'results'))
    print(out,flush=True)
    comp=root.parent/'CODE/USER/Component'
    files=[binary,target,source.parents[1]/'SHA256SUMS',root/'CMakeLists.txt']
    for folder in [root/'tools']:
        files.extend(p for p in folder.rglob('*') if p.suffix in ('.c','.cpp','.h','.hpp','.inc','.txt','.py'))
    if not binary.is_file():
        raise FileNotFoundError(f'{binary} unavailable, configure and build the requested target')
    files.extend((source/'meshes').rglob('*.stl'))
    meta=dict(branch=git('branch','--show-current'),git=git('rev-parse','HEAD'),status=git('status','--porcelain','-uall','--','.',str(comp)),
              frozen_batch=frozen,schema=3,build_identity=identity,binary=binary.name,config=cfg,sha256={os.path.relpath(p,root):digest(p) for p in files},
              imu='base_link origin, aligned',mujoco='4.0.0',result='running')
    manifest=out/'manifest.json'
    manifest.write_text(json.dumps(meta,indent=2))
    (out/'settings').write_text(''.join(f'{k} {v}\n' for k,v in cfg.items() if k!='commands'))
    (out/'script').write_text(''.join(' '.join(map(str,row))+'\n' for row in cfg['commands']))
    with (out/'stderr.log').open('w') as err:
        code=subprocess.run([binary,out],cwd=root,stderr=err).returncode
    changed=[p for p,h in meta['sha256'].items() if digest(root/p)!=h]
    if changed:
        code=code or 2
        meta['runtime_input_changed']=changed
    meta.update(exit_code=code,result='failed' if code else 'completed')
    meta['outputs_sha256']={p.name:digest(p) for p in out.iterdir() if p.is_file() and p.name!='manifest.json'}
    for f in out.glob('ticks*.csv'):
        peak=closure=0
        reasons=set()
        count=0
        with f.open() as stream:
            for count,row in enumerate(csv.DictReader(stream),1):
                closure=max(closure,float(row['residual']))
                peak=max(peak,max(abs(float(v)) for k,v in row.items() if k.endswith('_sent')))
                reasons.add(row.get('reason','fixture'))
                z=float(row['pos_z'])
        if count:
            meta[f.name]=dict(ticks=count,max_closure_m=closure,final_z=z,
                              reasons=sorted(reasons),submitted_peak=peak)
    manifest.write_text(json.dumps(meta,indent=2))
    if code:
        raise RuntimeError((out/'stderr.log').read_text() or code)
    if plot:
        subprocess.run([sys.executable,root/'tools/report.py',out],check=True)
    return out


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('configs',nargs='*',type=Path)
    p.add_argument('--fixture',action='store_true')
    p.add_argument('--viewer',action='store_true')
    p.add_argument('--no-plot',action='store_true')
    p.add_argument('--repeat',type=int,default=1)
    p.add_argument('--set',action='append',default=[])
    args=p.parse_args()
    for path in args.configs or [None]:
        changes=json.loads(path.read_text()) if path else {}
        for opt in args.set:
            k,v=opt.split('=',1)
            changes[k]=json.loads(v)
        if args.viewer:
            changes.update(viewer=1)
        for _ in range(args.repeat):
            run(Path((root/'build-current.txt').read_text().strip())/('dw_fixture' if args.fixture else 'dw_sim'),changes,not args.no_plot)
