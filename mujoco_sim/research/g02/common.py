"""Research only. Keep the production runner, environment and MJCF intact."""
import csv, gzip, hashlib, json, sys, os
from pathlib import Path
import numpy as np
import mujoco as mj

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DELIVERY = ROOT/'docs/CLASS_CTRL/G02_BATCH01_B'
sys.path.insert(0, str(ROOT/'tools'))
from build_identity import require, sha
from run import settings, run
from plot_semantics import mask_diagnostics

LIB = '90bc997a73efc90624a120f63eccd67441dfc6c705cd537357508f44757880ba'
LEGS = ('fr','rr','rl','fl')
JOINTS = ('roll','hip','knee_motor','knee_passive','rod_passive')
AXES = [l+'_'+j for l in LEGS for j in JOINTS[:3]]
PROFILES = dict(BASELINE={}, RIGID_REFERENCE=json.loads((HERE/'RIGID_REFERENCE/profile.json').read_text()))
STEPS = [1000,500,250,125]
POSES = dict(low=dict(z=.12, hip=0,knee=0), mid=dict(z=.28429935,hip=-.5,knee=.3), near={})
E = np.array([[1,0,0],[0,1,0],[0,0,1],[0,-1,1],[0,1,-1]])
norm = lambda x: np.linalg.norm(x,axis=-1)

def save(path,obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False,default=lambda x:x.item())+'\n')

def table(path,rows):
    with (gzip.open(path,'wt') if path.suffix=='.gz' else path.open('w')) as f:
        writer=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)

def read(path,mask=False):
    with gzip.open(path,'rt') as f:
        names=f.readline().strip().split(',')
        a=np.loadtxt(f,delimiter=',',ndmin=2)
    assert len(set(names))==len(names)==a.shape[1]
    d=dict(zip(names,a.T))
    if mask: mask_diagnostics(d)
    return d

def vec(d,prefix,keys='xyz'):
    return np.column_stack([d[prefix+k] for k in keys])

def verify(binary,version):
    info=require(binary, frozen=True)
    manifest=DELIVERY/'evidence/G01.sha256'
    assert sha(manifest)=='9eb53ccfe8e5b740ada279e4ab63763dfe7808bafe945ab210da15a1c0476fec'
    ledger={s[66:]:s[:64] for s in manifest.read_text().splitlines()}
    # Historical B binaries use the archived G01 input set. Only the declared
    # diagnostic update is allowed in the current workspace.
    patch=DELIVERY/'evidence/release/B_changes.json'
    assert sha(patch)=='c7c4566e325b75b2b20b45b1106e32739ce3ee3b7112458ac762846834e904b5'
    current=ledger|json.loads(patch.read_text())
    for k,h in current.items():
        if k.startswith('mujoco_sim/'):
            assert sha(ROOT.parent/k)==h,k
    a={k:h for k,h in info['snapshot'].items() if k.startswith('CODE/')}
    assert a and any(all(h==source[k] for k,h in info['snapshot'].items() if k not in a)
                     for source in (ledger,current))
    aid=hashlib.sha256(json.dumps(a,sort_keys=True).encode()).hexdigest()
    if version=='G01':
        assert all(ledger[k]==v for k,v in a.items())
    else:
        assert version==aid,'candidate requires exact SHA256 of A source map'
    # Reject an unexpected second mapping, including a deleted backing file.
    maps={line.split(maxsplit=5)[5].strip() for line in Path('/proc/self/maps').read_text().splitlines() if '/libmujoco.so' in line}
    r=info['runtime']
    assert maps=={r['path']} and sha(r['path'])==r['sha256']==LIB
    assert mj.mj_version()==r['runtime']==r['header']==4000000
    return dict(version=version,A_sha256=aid,python_maps=sorted(maps),identity=info,
                model_sha256=sha(ROOT/'models/flat.xml'),python=sys.version,numpy=np.__version__)

class Plant:
    def __init__(self,c):
        self.c=c
        m=self.m=mj.MjModel.from_xml_path(str(ROOT/'models/flat.xml'))
        m.opt.timestep=c['step_us']*1e-6
        for name in ('integrator','iterations','tolerance'):
            setattr(m.opt,name,c[name])
        m.eq_solref[:,0]=c['eq_time']
        m.eq_solimp[:,0]=c['eq_imp']
        floor=self.floor=m.geom('floor').id
        m.geom_priority[floor]=100
        m.geom_friction[floor,0]=c['friction']
        m.geom_solref[floor,0]=c['contact_time']
        self.pad=[m.geom(l+'_foot_collision_0').id for l in LEGS]
        self.tip=[m.site(l+'_tip').id for l in LEGS]
        ids=np.array([[m.joint(l+'_'+j).id for j in JOINTS] for l in LEGS])
        self.q=m.jnt_qposadr[ids]
        self.v=m.jnt_dofadr[ids]
        self.u=np.array([m.actuator(a+'_actuator').id for a in AXES])
        assert np.array_equal(m.actuator_trnid[self.u,0],ids[:,:3].ravel())
        assert np.all(m.actuator_gear[self.u,0]==1)
        assert [m.equality(i).name for i in range(m.neq)]==[l+'_loop' for l in LEGS]
        assert m.joint('floating_base').id==0 and m.nv==26 and not mj.mj_isSparse(m)
        self.d=d=mj.MjData(m)
        d.qpos[2]=c['z']
        d.qpos[self.q]=E@[c['roll'],c['hip'],c['knee']]
        mj.mj_forward(m,d)

    def J(self,d):
        assert np.all(d.efc_type[:12]==mj.mjtConstraint.mjCNSTR_EQUALITY)
        assert np.array_equal(d.efc_id[:12],np.repeat(np.arange(4),3))
        return d.efc_J.reshape(-1,26)[:12]
