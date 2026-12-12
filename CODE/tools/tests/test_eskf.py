#!/usr/bin/env python3
"""Exercise the firmware ESKF against independently constructed rotation matrices."""
import argparse
import ctypes as ct
from pathlib import Path
import math
import os
import subprocess
import tempfile
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
V3 = ct.c_float * 3
G = 9.80665

class Config(ct.Structure):
    _fields_ = [('gyro_noise',ct.c_float),('bias_walk',ct.c_float),
                ('accel_noise',ct.c_float),('adaptive',ct.c_bool)]

class Filter(ct.Structure):
    _fields_ = [('q',ct.c_float*4),('bias',V3),('P',(ct.c_float*6)*6)] + [
        (x,ct.c_float) for x in ('dt','accel_norm','innovation','nis','r_scale')] + [
        ('accepted',ct.c_uint32),('rejected',ct.c_uint32),('update',ct.c_int),
        ('valid',ct.c_bool),('config',Config)]

def setup(path):
    source = ROOT/'USER/Component/eskf/eskf.c'
    subprocess.run([os.environ.get('CC','cc'),'-std=c11','-O2','-Wall','-Wextra','-Werror',
                    '-shared','-fPIC',source,'-lm','-o',path],check=True)
    lib=ct.CDLL(str(path))
    ref=ct.POINTER(Filter)
    lib.eskf_reset.argtypes=[ref,Config]
    lib.eskf_start.argtypes=[ref,V3,V3]
    lib.eskf_start.restype=ct.c_bool
    lib.eskf_predict.argtypes=[ref,V3,ct.c_float]
    lib.eskf_predict.restype=ct.c_bool
    lib.eskf_accel.argtypes=[ref,V3]
    lib.eskf_accel.restype=ct.c_int
    lib.eskf_gravity.argtypes=[ref,V3]
    return lib

def rot(roll,pitch,yaw):
    cr,sr=math.cos(roll),math.sin(roll)
    cp,sp=math.cos(pitch),math.sin(pitch)
    cy,sy=math.cos(yaw),math.sin(yaw)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],
                     [-sp,cp*sr,cp*cr]])

def angles(q):
    w,x,y,z=q
    return np.array([math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
                     math.asin(np.clip(2*(w*y-z*x),-1,1)),
                     math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))])

def rotvec(r):
    half = .5*np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])
    s=np.linalg.norm(half)
    return half if s<1e-12 else half*(math.atan2(s,(np.trace(r)-1)*.5)/s)

def gravity(lib,f):
    vec=V3()
    lib.eskf_gravity(f,vec)
    return np.array(vec)

def make(lib, r, adaptive=True, bias=(0,0,0)):
    cfg=Config.in_dll(lib,'eskf_default')
    f=Filter()
    lib.eskf_reset(f,Config(cfg.gyro_noise,cfg.bias_walk,cfg.accel_noise,adaptive))
    assert lib.eskf_start(f,V3(*(G*r[2])),V3(*bias))
    return f

def unit_checks(lib):
    for roll,pitch in [(0,0),(.35,0),(-.35,0),(0,.45),(0,-.45),(.24,-.31)]:
        r=rot(roll,pitch,0)
        f=make(lib,r)
        assert np.allclose(gravity(lib,f),-r[2],atol=1e-6)
        assert np.allclose(angles(f.q),[roll,pitch,0],atol=1e-6)
        # Independent small-angle derivative of R^T z for right injection.
        h=r[2]
        for i in range(3):
            d=np.zeros(3); d[i]=1e-5
            numeric=((r@rot(*d))[2]-h)/d[i]
            assert np.allclose(numeric,np.cross(h,np.eye(3)[i]),atol=6e-6)
    for axis in range(3):
        for sign in (-1,1):
            f=make(lib,np.eye(3))
            axis_rotation=np.zeros(3); axis_rotation[axis]=sign*.4
            for _ in range(1000): assert lib.eskf_predict(f,V3(*axis_rotation),.001)
            assert np.allclose(gravity(lib,f),-rot(*axis_rotation)[2],atol=2e-5)
            assert np.allclose(angles(f.q),axis_rotation,atol=2e-5)
    f=make(lib,np.eye(3))
    before=list(f.q)
    for dt in (0,-.001,.011,float('nan')):
        assert not lib.eskf_predict(f,V3(0,0,0),dt) and list(f.q)==before
    assert not lib.eskf_predict(f,V3(float('inf'),0,0),.001)
    assert lib.eskf_accel(f,V3(float('nan'),0,0))==2
    assert lib.eskf_accel(f,V3(9,0,G))==2
    assert lib.eskf_accel(f,V3(0,0,G))==1
    # Without heading information an unmodelled z bias integrates into yaw.
    for _ in range(4000):
        assert lib.eskf_predict(f,V3(0,0,.02),.001)
        if _%4==0: assert lib.eskf_accel(f,V3(0,0,G))==1
    assert abs(angles(f.q)[2]-.08)<1e-4 and np.allclose(gravity(lib,f),[0,0,-1],atol=1e-6)
    for _ in range(24000):
        assert lib.eskf_predict(f,V3(0,0,0),.005)
        assert lib.eskf_accel(f,V3(0,0,G))==1
    assert np.linalg.eigvalsh(np.array(f.P))[0]>0
    print('PASS stationary roll/pitch, both signs and all axes, finite differences, rejected samples/dt and relative yaw drift')

def scenario(lib,out):
    rng=np.random.default_rng(723088)
    fs=[make(lib,np.eye(3),False),make(lib,np.eye(3),True)]
    bias=np.array([.023,-.018,.009])
    prev=np.eye(3)
    m=25_000
    dt=rng.uniform(.00085,.00115,m)
    times=dt.cumsum()
    next_accel=0
    rows=[]
    min_eigen=1.0
    for i,(t,span) in enumerate(zip(times,dt)):
        if t<4:
            truth=np.zeros(3)
        else:
            z=t-4
            truth=np.array([.27*np.sin(.72*z),.24*np.sin(.91*z),.25*np.sin(.44*z)])
        r=rot(*truth)
        gyro=rotvec(prev.T@r)/span+bias+rng.normal(0,.004,3)
        prev=r
        for f in fs: assert lib.eskf_predict(f,V3(*gyro),span)
        if t>=next_accel:
            next_accel += .00125
            force=G*r[2]+rng.normal(0,.06,3)
            if 7<=t<7.45: force += [8,2,1]
            if 12<=t<15.2: force += [3.2,-2,1.0]
            if 19<=t<19.65:
                # Magnitude remains g: an independent disturbed direction.
                force=G*(r@rot(.55,0,0))[2]
            for f in fs: lib.eskf_accel(f,V3(*force))
        if i%100==0:
            for f in fs:
                p=np.array(f.P)
                assert f.valid and np.isfinite(p).all()
                assert np.max(abs(p-p.T))<2e-6
                min_eigen=min(min_eigen,float(np.linalg.eigvalsh(p)[0]))
                assert abs(np.linalg.norm(f.q)-1)<2e-6
        if i%10==0:
            rows.append([t,*truth,*(-r[2]),*bias]+[
                x for f in fs for x in [*angles(f.q),*gravity(lib,f),*f.bias,f.r_scale,f.nis,f.update,
                                         *[f.P[k][k] for k in range(6)]]])
    data=np.array(rows)
    err=np.stack([np.linalg.norm(data[:,10:12]-data[:,1:3],axis=1),
                  np.linalg.norm(data[:,28:30]-data[:,1:3],axis=1)],axis=1)*180/np.pi
    window=(data[:,0]>=7)&(data[:,0]<21)
    quiet=(data[:,0]>=2)&(data[:,0]<4)
    rmse=np.sqrt(np.mean(err[window]**2,axis=0))
    peak=np.max(err[window],axis=0)
    settled=(data[:,0]>=21)
    print(f'tilt RMSE fixed/adaptive={rmse}; peak={peak}; static RMSE={np.sqrt(np.mean(err[quiet]**2,axis=0))}')
    print(f'recovery RMSE={np.sqrt(np.mean(err[settled]**2,axis=0))}; bias={list(fs[1].bias)}; '
          f'accepted/rejected={fs[1].accepted}/{fs[1].rejected}; min eigenvalue={min_eigen:.3g}')
    assert rmse[1] < .75*rmse[0] and peak[1]<peak[0]
    assert np.sqrt(np.mean(err[quiet,1]**2))<.5 and np.sqrt(np.mean(err[settled,1]**2))<1.5
    assert min_eigen>0 and fs[1].rejected>150 and fs[1].accepted>12000
    assert np.linalg.norm(np.array(fs[1].bias)[:2]-bias[:2])<.015
    columns=['s','roll','pitch','yaw','gx','gy','gz','bx','by','bz']
    for suffix in ['fixed','adaptive']:
        columns += [x+'_'+suffix for x in ['roll','pitch','yaw','gx','gy','gz','bx','by','bz','Rscale',
                    'NIS','update','Ptx','Pty','Ptz','Pbx','Pby','Pbz']]
    np.savetxt(out/'eskf-timeseries.csv',data,delimiter=',',header=','.join(columns),comments='',fmt='%.8g')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'font.size':10})
    fig,axes=plt.subplots(3,2,figsize=(12,9),sharex=True,layout='constrained')
    time=data[:,0]
    for ix,(ax,name) in enumerate(zip(axes.flat[:2],['Roll','Pitch'])):
        ax.plot(time,np.rad2deg(data[:,1+ix]),label='Truth',color='#252b30',lw=1.5)
        ax.plot(time,np.rad2deg(data[:,10+ix]),label='Fixed R',color='#b54c37',lw=1)
        ax.plot(time,np.rad2deg(data[:,28+ix]),label='Adaptive',color='#087d83',lw=1)
        ax.set_ylabel('degrees');ax.set_title(name);ax.legend(loc='upper right',fontsize=8)
    ax=axes[1,0]
    for i,(name,color) in enumerate(zip(['X','Y','Z'],['#087d83','#b54c37','#5367a1'])):
        ax.plot(time,data[:,34+i],label=name,color=color)
        ax.axhline(bias[i],ls=':',color=color,alpha=.6)
    ax.set_title('Gyroscope bias');ax.set_ylabel('rad/s');ax.legend()
    ax=axes[1,1]
    ax.plot(time,err[:,0],label='Fixed R',color='#b54c37');ax.plot(time,err[:,1],label='Adaptive',color='#087d83')
    ax.set_title('Combined roll / pitch error');ax.set_ylabel('degrees');ax.legend()
    ax=axes[2,0]
    ax.plot(time,data[:,37],color='#087d83',label='R variance multiplier')
    reject=data[:,39]==2
    ax.scatter(time[reject],data[reject,37],s=3,color='#b54c37',label='Rejected sample')
    ax.set_title('Adaptive observation');ax.set_ylabel('scale');ax.set_xlabel('seconds');ax.legend()
    ax=axes[2,1]
    for i,(name,color) in enumerate(zip(['X','Y','Z'],['#087d83','#b54c37','#5367a1'])):
        ax.plot(time,data[:,31+i],label=name,color=color)
        ax.plot(time,data[:,4+i],ls=':',color=color,alpha=.5)
    ax.set_title('Gravity in body coordinates');ax.set_xlabel('seconds');ax.legend()
    for ax in axes.flat:
        for a,b in [(7,7.45),(12,15.2),(19,19.65)]: ax.axvspan(a,b,color='#edc967',alpha=.17)
        ax.grid(axis='y',alpha=.15)
    fig.suptitle('Adaptive ESKF on independently generated IMU samples')
    fig.savefig(out/'eskf-comparison.png',dpi=165)
    fig,ax=plt.subplots(figsize=(9,4),layout='constrained')
    for i,label in enumerate(['angle x','angle y','angle z','bias x','bias y','bias z']):
        ax.semilogy(time,data[:,40+i],label=label)
    ax.set(xlabel='seconds',ylabel='variance (rad² or (rad/s)²)',title='Adaptive covariance diagonal')
    ax.legend(ncol=3)
    fig.savefig(out/'eskf-covariance.png',dpi=165)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        lib=setup(Path(tmp)/'eskf.so')
        unit_checks(lib)
        scenario(lib,args.out)
