"""Independent geometry and virtual-work checks. Never linked into the simulator."""
import hashlib
import itertools
import json
import subprocess
import sys
from pathlib import Path
import numpy as np
import mujoco as mj
from derive import root, source, target, derive

legs=('fr','rr','rl','fl')
names=('roll','hip','knee_motor','knee_passive','rod_passive')
E=np.array([[1,0,0],[0,1,0],[0,0,1],[0,-1,1],[0,1,-1]])
report={}
package=source.parents[1]
for line in (package/'SHA256SUMS').read_text().splitlines():
    digest,path=line.split(maxsplit=1)
    assert hashlib.sha256((package/path).read_bytes()).hexdigest()==digest,path
assert target.read_text()==derive()
report['resources']=len((package/'SHA256SUMS').read_text().splitlines())
m=mj.MjModel.from_xml_path(str(target))
d=mj.MjData(m)
assert (m.nq,m.nv,m.nu,m.neq)==(27,26,12,4)
assert (m.body_inertia[1:]>0).all()
rng=np.random.default_rng(42)
joints=np.array([[m.joint(l+'_'+j).id for j in names] for l in legs])
for l,ids in zip(legs,joints):
    for j,b,parent in zip(ids,['carrier','thigh','rocker','shank','rod'],['base_link',l+'_carrier',l+'_carrier',l+'_thigh',l+'_rocker']):
        body=m.body(l+'_'+b).id
        assert m.jnt_bodyid[j]==body and m.body_parentid[body]==m.body(parent).id
    assert m.body_parentid[m.body(l+'_foot').id]==m.body(l+'_shank').id
    np.testing.assert_equal(m.jnt_axis[ids],[[1,0,0]]+[[0,1,0]]*4)
    for j in ids[:3]:
        u=m.actuator(m.joint(j).name+'_actuator').id
        assert m.actuator_gear[u,0]==1 and m.actuator_trnid[u,0]==j
        np.testing.assert_allclose(m.actuator_ctrlrange[u],[-31.7,31.7])
q=m.jnt_qposadr[joints]
v=m.jnt_dofadr[joints]
assert not m.qpos0[q].any()
limits=m.jnt_range[joints]
lo,hi=limits[0,:3].T
np.testing.assert_equal(limits,np.tile(limits[0],(4,1,1)))
poses=[np.tile(p,(4,1)) for p in [[0,-1,.6],[0,0,0],*itertools.product(*zip(lo,hi)),[0,-1.5,1.3],[0,-.4,.4]]]
poses.extend(rng.uniform(lo,hi,(4,3)) for _ in range(180))
checks=[]
peaks={}
positions={l:[] for l in legs}
def peak(k,x):
    peaks[k]=max(peaks.get(k,0),float(np.max(np.abs(x))))
for n,pose in enumerate(poses):
    tree=pose@E.T
    if (tree<limits[:,:,0]-1e-10).any() or (tree>limits[:,:,1]+1e-10).any():
        continue
    d.qpos[q]=tree
    mj.mj_forward(m,d)
    eq=d.efc_type==mj.mjtConstraint.mjCNSTR_EQUALITY
    peak('closure_m',d.efc_pos[eq])
    singular=np.linalg.svd(d.efc_J.reshape(-1,m.nv)[eq],compute_uv=False)
    assert (singular>1e-7).sum()==8
    if n==0:
        pads=[]
        for leg in legs:
            gid=m.geom(leg+'_foot_collision_0').id
            mesh=m.geom_dataid[gid]
            start=m.mesh_vertadr[mesh]
            vertices=m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
            bottom=np.min(vertices@d.geom_xmat[gid].reshape(3,3)[2])+d.geom_xpos[gid,2]
            pads.append(float(d.site(leg+'_tip').xpos[2]-bottom))
        report['pad_stand_m']=pads
        com=d.subtree_com[m.body('base_link').id]-d.qpos[:3]
        inertia=np.zeros((3,3))
        for b in range(1,m.nbody):
            r=d.xipos[b]-d.subtree_com[1]
            R=d.ximat[b].reshape(3,3)
            inertia+=R@np.diag(m.body_inertia[b])@R.T+m.body_mass[b]*(r@r*np.eye(3)-np.outer(r,r))
        report.update(stand_com=com.tolist(),stand_inertia=inertia.tolist(),stand_singular=singular.tolist())
    for a,l in enumerate(legs):
        mj.mj_forward(m,d)
        site=m.site(l+'_tip').id
        x=d.site_xpos[site]-d.qpos[:3]
        positions[l].append(x)
        jac=np.zeros((3,m.nv))
        mj.mj_jacSite(m,d,jac,None,site)
        J=jac[:,v[a]]@E
        fd=np.zeros((3,3))
        for col in range(3):
            for sign in [1,-1]:
                d.qpos[q[a]]=tree[a]+sign*1e-6*E[:,col]
                mj.mj_forward(m,d)
                fd[:,col]+=sign*d.site_xpos[site]/2e-6
        d.qpos[q[a]]=tree[a]
        peak('jac_fd',J-fd)
        peak('wrong_direct_columns',jac[:,v[a,:3]]-fd)
        force,rate=rng.normal(size=(2,3))
        tau=np.zeros(m.nv)
        # Restore before independent force projection.
        mj.mj_forward(m,d)
        tau[:]=0
        mj.mj_applyFT(m,d,force,np.zeros(3),d.site_xpos[site],m.site_bodyid[site],tau)
        projected=E.T@tau[v[a]]
        peak('torque_Nm',projected-fd.T@force)
        peak('power_W',projected@rate-force@fd@rate)
        checks.append((a,pose[a],x,J))
assert peaks['closure_m']<1e-7 and peaks['jac_fd']<1e-7 and peaks['power_W']<1e-7
report.update(samples=len(checks),maxima=peaks,workspace={l:dict(stand=p[0].tolist(),lower=np.min(p,0).tolist(),upper=np.max(p,0).tolist()) for l,p in positions.items()})
probe=Path(sys.argv[2]).parent/'core_probe' if len(sys.argv)>2 else Path((root/'build-current.txt').read_text().strip())/'core_probe'
if len(sys.argv)<4 or sys.argv[3]=="ON":
    data=''.join('%d %.12g %.12g %.12g\n'%(a,*pose) for a,pose,x,J in checks)
    lines=subprocess.check_output([probe],input=data,text=True).splitlines()
    params=np.fromstring(lines.pop(0),sep=' ')
    mounts=[]
    for l in legs:
        pos=m.body(l+'_carrier').pos.copy()
        pos[0]+=m.body(l+'_thigh').pos[0]
        mounts.extend(pos)
    foot=m.body('fr_foot').pos
    ref=np.r_[m.body_mass.sum(),com,np.diag(inertia),m.site('imu').pos,mounts,-m.body('fr_shank').pos[0],foot[0],foot[2],abs(m.body('fr_thigh').pos[1]+foot[1]),pads[0],m.actuator_ctrlrange[0,1],lo,hi,[0,-1,.6]]
    labels=['mass','com','inertia','imu','mount','thigh','shank_x','shank_z','lateral','pad','peak','q_min','q_max','stand']
    edges=[0,1,4,7,10,22,23,24,25,26,27,28,31,34,37]
    report['parameters']={}
    for k,i,j in zip(labels,edges,edges[1:]):
        report['parameters'][k]=dict(core=params[i:j].tolist(),model=ref[i:j].tolist(),match=bool(np.allclose(params[i:j],ref[i:j],atol=2e-6)))
    from control_domain import allowed,alternatives
    margin=params[-1]
    failures=[]
    report["domain_contract"]="r1-branch-v1"
    report["classified_samples"]=[]
    report['branch_changes']=[]
    for (a,p,x,J),line in zip(checks,lines,strict=True):
        vals=np.fromstring(line,sep=' ') if line!='reject' else []
        if len(vals)>=12:
            peak('core_fk',x-vals[:3])
            peak('core_J',J-vals[3:12].reshape(3,3))
        valid=allowed(p,lo,hi,margin)
        options=alternatives(x,a,lo,hi,margin)
        expected=valid or bool(options)
        report['classified_samples'].append(dict(leg=legs[a],q=p.tolist(),control_domain=valid,legal_alternatives=len(options),ik_success=len(vals)==15))
        if (len(vals)==15)!=expected:
            failures.append([legs[a],p.tolist(),line,expected])
        if len(vals)==15:
            sol=vals[-3:]
            assert allowed(sol,lo,hi,margin)
            peak('ik_seed_error',p-sol)
            d.qpos[q[a]]=E@sol
            mj.mj_forward(m,d)
            residual=d.site_xpos[m.site(legs[a]+'_tip').id]-d.qpos[:3]-x
            peak('ik_endpoint_m',residual)
            if np.max(abs(p-sol))>1e-4:
                report['branch_changes'].append(dict(leg=legs[a],seed=p.tolist(),ik=sol.tolist(),error_m=residual.tolist(),sigma_min=np.linalg.svd(J,compute_uv=False)[-1]))
    report['rejected']=failures
    report['core_pass']=not failures and max(peaks.get(k,1) for k in ('core_fk','core_J','ik_endpoint_m'))<3e-6
out=root/'results/audit.json'
out.parent.mkdir(exist_ok=True)
out.write_text(json.dumps(report,indent=2))
print(out,len(checks),peaks,len(report.get('rejected',[])))
if not report.get('core_pass',True):
    sys.exit('core cross-check failed, see audit.json')
