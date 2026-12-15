from run import run as original_run,root,settings
def run(*a,**kw):return original_run(*a,**kw,frozen=True)
import numpy as np
import sys
import json
from pathlib import Path

binary=Path(sys.argv[2])
def trial(changes,exe=binary):
    path=run(exe,changes)
    rows=np.genfromtxt(path/'ticks0.csv',delimiter=',',names=True)
    assert len(rows)==round(changes.get('duration',1)*500)
    np.testing.assert_array_equal(rows['tick'],np.arange(len(rows)))
    np.testing.assert_allclose(np.diff(rows['t']),.002)
    assert np.isfinite(rows["pos_z"]).all()
    return rows

axes=[l+'_'+j for l in ('fr','rr','rl','fl') for j in ('roll','hip','knee_motor')]
for a in range(12):
    r=trial(dict(duration=.008,axis=a,torque=-.12,pulse_us=2000))
    for b,k in enumerate(axes):
        np.testing.assert_allclose(r[k+'_sent'],[-.12 if a==b else 0,0,0,0])
        np.testing.assert_allclose(r[k+'_fb'],r[k+'_prev'])
        np.testing.assert_allclose(r[k+'_q'],r[k+'_true'])
        np.testing.assert_allclose(r[k+'_dq'],r[k+'_vtrue'])
stress=json.loads((root/'config/stress.json').read_text())
r=trial(stress)
assert r['stop'][40] and not r['stop'][50] and r['epoch'][50]==3
assert not r['permit'][22] and r['permit'][10]
assert r['imu_us'][10]==18000 and r['motor_us'][10]==17500
for a,k in enumerate(axes):
    assert r[k+'_sent'][10]==(-1)**a*.15 and r[k+'_sent'][40]==0
def compare(a,b):
    cols=[k for k in a.dtype.names if k not in ['control_us','physics_us','sample_us','wall_s'] and not k.startswith('profile_')]
    for k in cols:
        np.testing.assert_array_equal(a[k],b[k])
compare(r,trial(stress))
results=[]
for dt in (1000,500,250):
    for torque in (0,.2):
        r=trial(dict(step_us=dt,axis=-1,torque=torque))
        assert r['residual'].max()<.002 and r['pos_z'][-1]<.15
        assert np.max(r['fr_grf_z'])>1 and np.min(r['fr_grf_z'])>=0
        np.testing.assert_allclose([r['acc_'+x][0] for x in 'xyz'],0,atol=1e-5)
        for x in 'xyz':
            np.testing.assert_allclose(r['gyro_'+x],r['omega_'+x],atol=1e-5)
        results.append(dict(step_us=dt,torque=torque,closure=r['residual'].max(),z=r['pos_z'][-1],peak_fr_N=r['fr_grf_z'].max()))
(root/'results/scan.json').write_text(json.dumps(results,indent=2))
core=binary.with_name('dw_sim')
if sys.argv[3]=="ON":
    cfg=dict(stress,torque=0)
    r=trial(cfg,core)
    compare(r,trial(cfg,core))
    for k in axes:
        assert not r[k+'_sent'][r['request_stop']==1].any()
    for p in ('include/input.hpp','include/controller.hpp','src/controller.cpp'):
        text=(root/p).read_text()
        assert not any(s in text for s in ('mujoco','mjData','Plant','xpos','qpos','contactForce','Oracle'))
    active=dict(duration=.16,commands=[[20000,1,0,.36,0,0],[120000,1,0,.36,0,1]])
    r=trial(active,core)
    compare(r,trial(active,core))
    assert r['torque_valid'][20] and r['reason'][60]==64
    for k in axes:
        assert not r[k+'_sent'][60:].any()
out=run(binary,dict(duration=.05),plot=True)
assert (out/'analysis.pdf').stat().st_size>10000
