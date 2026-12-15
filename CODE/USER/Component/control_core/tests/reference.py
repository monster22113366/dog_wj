"""Compile the exact locked C files out of git objects. No source checkout."""
import ctypes as ct
import json
from pathlib import Path
import subprocess
import sys
import mujoco

rev='65859eba93bc6dfc758f379b8981bb044415b166'
repo=Path(sys.argv[1])
root=Path(__file__).resolve().parents[1]
build=Path('build/dw/reference').resolve()
build.mkdir(parents=True,exist_ok=True)
mj=Path(mujoco.__file__).parent
files=['include/'+n+'.h' for n in ['robot','motion_capacity','contact_qp']]
files+=['src/'+n+'.c' for n in ['layer3_control/contact_qp','layer2_planning/foot_trajectory','layer2_planning/adaptive_trot','layer3_control/vmc']]
for f in files:
    data=subprocess.check_output(['git','-C',repo,'show',rev+':'+f])
    (build/Path(f).name).write_bytes(data)
fixture=r'''
static void fill(ContactQP*q,int n){
 for(int l=0;l<4;l++){
  q->active[l]=(n+1)&(1<<l);
  q->frame[l][2]=q->frame[l][3]=q->frame[l][7]=1;
  q->mu[l]=.65;q->max_normal[l]=l==0?48:160;
  q->arm[l][0]=l%2?.21:-.21;q->arm[l][1]=l<2?-.17:.17;q->arm[l][2]=-.38;
  for(int k=0;k<3;k++){q->jac[l][k][k]=.2+.03*k;q->prev[l][k]=k==2?20:0;
   q->lo[l][k]=-12;q->hi[l][k]=14;}
 }
 q->goal[0]=n*3-20;q->goal[1]=3;q->goal[2]=126;q->goal[4]=2;
}
void test(int n,double*out){
 ContactQP q={0};JointCommand j={0};fill(&q,n);contact_qp(&q,&j);
 for(int l=0;l<4;l++)for(int k=0;k<3;k++)out[l*3+k]=j.force[l][k];
 out[12]=j.iterations;out[13]=j.qp_status;out[14]=j.gap;
'''
a=r'''
#include "contact_qp.h"
void vmc_wrench(const RobotModel*,const Config*,const RobotState*,const Plan*,double*);
'''+fixture+r'''
 double start[3]={.22,-.17,.02},end[3]={.28,-.16,.024};
 polynomial_swing(start,end,n/14.,.07,out+15,out+18,.215);
 Config cfg={.features=CADENCE|DUTY|CLEARANCE,.duty=.57,.body_kp={110,110,650},.body_kd={60,60,105},.rot_kp={120,125,65},.rot_kd={18,20,12}};
 AdaptiveTrot ad={.hz=2,.duty=.57,.height=.07,.filtered_vx=.035*n,.scuff=n%2,.delayed_contact=n%3==1};
 adaptive_commit(&ad,&cfg,.5,.25);out[21]=ad.hz;out[22]=ad.duty;out[23]=ad.height;
 RobotModel m={.mass=12.93352436};RobotState s={.quat={1},.pos={0,0,.39},.vel={.01*n,0,.02}};
 Plan p={.feedback=1,.pos={.02,0,.4},.vel={.2,0,0},.rpy={0,0,0},.omega={0,0,.3}};
 s.quat[0]=cos(.005*n);s.quat[3]=-sin(.005*n);vmc_wrench(&m,&cfg,&s,&p,out+24);
}'''
b=r'''
#include "plan.c"
#include "actuate.c"
'''+fixture+r'''
 dw_context c={.params=&dw_default_params,.since_lift=.25,.filtered_vx=.035*n,.scuff=n%2,.late=n%3==1,
 .diag={.phase={DW_SWING},.cadence_hz=2,.duty=.57,.clearance=.07,.accepted_vx=.5},
 .phase_s={.215*n/14},.anchor={{.22,-.17,.02}},.landing={{.28,-.16,.024}}};
 track(&c,0,.002);for(int k=0;k<3;k++){out[15+k]=c.diag.foot_goal_W[0][k];out[18+k]=c.diag.foot_speed_W[0][k];}
 /* Match locked Go2 fixture only. Deployed dog_wj uses 28 mm. */
 dw_params fixture_params=dw_default_params;fixture_params.control.clearance=.07f;c.params=&fixture_params;
 dw_legacy_commit(&c);out[21]=c.diag.cadence_hz;out[22]=c.diag.duty;out[23]=c.diag.clearance;
 c.R[2][2]=1;c.R[0][0]=c.R[1][1]=cos(.01*n);c.R[0][1]=sin(.01*n);c.R[1][0]=-sin(.01*n);c.body_ref[0]=.02;c.x[3]=.01*n;c.x[5]=.02;
 c.diag.height=.39;c.diag.height_ref=.4;c.diag.accepted_vx=.2;c.diag.yaw_rate=.3;
 wrench(&c);for(int k=0;k<6;k++)out[24+k]=c.diag.desired_wrench[k];
}'''
def run(name,wrapper,args):
    path=build/(name+'.so')
    subprocess.run(['cc','-O2','-ffp-contract=off','-shared','-fPIC','-o',path,'-x','c','-', '-x','none',*args,'-lm'],input=wrapper.encode(),check=True)
    fn=ct.CDLL(str(path)).test
    fn.restype=None
    rows=[]
    for n in range(15):
        buf=(ct.c_double*30)()
        fn(n,buf)
        rows.append(list(buf))
    return rows
orig=run('locked',a,['-I'+str(build),'-I'+str(mj/'include'),*[build/Path(f).name for f in files[3:]],next(mj.glob('libmujoco.so*'))])
port=run('port',b,['-I'+str(root/'src'),'-I'+str(root/'include'),*[root/'src'/(f+'.c') for f in ('contact_qp','leg','control','estimate')],*sorted((root/'src/scheme_a').glob('*.c'))])
for a,b in zip(orig,port):
    if a[12:14]!=b[12:14]:print(a[:15],b[:15],file=sys.stderr)
result=dict(revision=rev,fixtures=len(orig),statuses=[row[13] for row in orig])
for key,lo,hi,tol in [('qp',0,15,1e-8),('swing',15,21,3e-6),('adaptive',21,24,3e-7),('vmc',24,30,3e-5)]:
    err=max(abs(x[k]-y[k]) for x,y in zip(orig,port) for k in range(lo,hi))
    result[key]=dict(max_abs=err,tolerance=tol)
    assert err<tol,(key,err)
print(json.dumps(result))
