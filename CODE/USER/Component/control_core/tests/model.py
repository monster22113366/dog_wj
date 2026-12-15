"""Offline oracle only. Run from CODE with MuJoCo and NumPy."""
import ctypes as ct
import json
from pathlib import Path
import subprocess
import numpy as np
import mujoco as mj

root = Path(__file__).resolve().parents[1]
out = Path('build/dw')
out.mkdir(parents=True, exist_ok=True)
subprocess.run(['cc','-shared','-fPIC','-I'+str(root/'include'),
                *map(str,(root/'src').rglob('*.c')),'-lm','-o',out/'model.so'],check=True)
lib = ct.CDLL(str(out/'model.so'))
robot = ct.byref(ct.c_float.in_dll(lib,'dw_default_params'))
lib.dw_fk.restype = lib.dw_ik.restype = ct.c_bool
model = mj.MjModel.from_xml_path(str(next(Path('../mujoco_sim/docs').rglob('v2dgg_floating.xml'))))
d = mj.MjData(model)
rng = np.random.default_rng(42)
errors = dict(gravity=0, closure=0, position=0, jacobian=0, velocity=0, work=0, roundtrip=0)
def check(name, diff, tol):
    err = float(np.max(np.abs(diff)))
    assert err < tol,(name,err,q)
    errors[name] = max(errors[name],err)
def fk(q):
    x,j = np.zeros(3,'f'),np.zeros((3,3),'f')
    assert lib.dw_fk(robot,l,q.ctypes,x.ctypes,j.ctypes)
    return x,j
count = 0
control_ik=0
lib.dw_control_q.restype=ct.c_bool
for l,leg in enumerate(('fr','rr','rl','fl')):
    js = [d.joint(leg+'_'+n) for n in ('roll','hip','knee_motor','knee_passive','rod_passive')]
    def pose(q):
        r,h,k = map(float,q)
        for joint,val in zip(js,(r,h,k,k-h,h-k)):
            joint.qpos[0] = val
        mj.mj_forward(model,d)
        return d.body(leg+'_foot').xpos-d.xpos[1]
    samples = rng.uniform([-.45,-1.8,-.7],[.45,.45,1.5],(300,3))
    for q in np.array([*samples,[0,-1,.6],[-.45,-1.8,-.7],[.45,.45,1.5],[0,0,0]],'f'):
        if abs(q[2]-q[1])>2.8: continue
        x,J = fk(q)
        check('position',x-pose(q),1e-7)
        check('closure',d.site(leg+'_shank_E').xpos-d.site(leg+'_rod_E').xpos,3e-9)
        up=np.array([0,0,1],'f')
        tau=np.zeros(3,'f')
        lib.dw_gravity(q.ctypes,l,up.ctypes,tau.ctypes)
        r,h,k,a,b=[j.qfrc_bias[0] for j in js]
        check('gravity',tau-[r,h-a+b,k+a-b],1e-6)
        fd = np.column_stack([(pose(q+e)-pose(q-e))/2e-6 for e in np.eye(3)*1e-6])
        check('jacobian',J-fd,1e-7)
        v,F = rng.normal(size=(2,3))
        check('velocity',J@v-fd@v,5e-7)
        check('work',(J.T@F)@v-F@(fd@v),1e-6)
        result = np.zeros(3,'f')
        ok=lib.dw_ik(robot,l,x.ctypes,q.ctypes,result.ctypes)
        if lib.dw_control_q(robot,q.ctypes):assert ok
        if ok:
            assert lib.dw_control_q(robot,result.ctypes)
            check('roundtrip',fk(result)[0]-x,2e-6)
            control_ik+=1
        count += 1
    bad = np.full(3,2,'f')
    assert not lib.dw_ik(robot,l,bad.ctypes,q.ctypes,result.ctypes)
    assert not lib.dw_fk(robot,l,bad.ctypes,x.ctypes,J.ctypes)
print(json.dumps(dict(samples=count,control_ik=control_ik,max_error=errors,mujoco=mj.__version__)))
