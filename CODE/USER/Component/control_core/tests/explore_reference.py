"""Replay identical observations through locked explore sources and port sources."""
from pathlib import Path
import subprocess as S,ctypes as C,json,sys
repo=sys.argv[1];rev='65859eba93bc6dfc758f379b8981bb044415b166'
b=Path('build/r1-explore');b.mkdir(parents=True,exist_ok=True)
names=['exploration','explore_gait','motion_evaluation','speed_protection']
for name in names:(b/(name+'.c')).write_bytes(S.check_output(['git','-C',repo,'show',rev+':src/layer2_planning/'+name+'.c']))
for name in ['robot','motion_capacity']:(b/(name+'.h')).write_bytes(S.check_output(['git','-C',repo,'show',rev+':include/'+name+'.h']))
# Only the simulator include is replaced. Original algorithm function bodies stay exact.
p=b/'robot.h';p.write_text(p.read_text().replace('#include <mujoco/mujoco.h>','typedef struct mjModel_ mjModel;typedef struct mjData_ mjData;'))
wrapper='''#include "robot.h"
#include <string.h>
void replay(double*out){
 GaitRuntime g={0};Config c={.features=31,.ctrl_dt=.002,.nominal_speed=.3,.stand_height=.42,.swing_dq_limit=12};
 RobotState s={.quat={1},.pos={0,0,.42},.com={0,0,.39}};
 for(int n=0;n<4000;n++){
 s.t=n*.002;s.vel[0]=n<1800?.28:.12;g.phase=n%250<110?STEP:PREPARE;g.since=s.t-(n%250)*.002;
 g.feedback.time=s.t-.002;g.feedback.torque_usage=n>2000&&n<2200?.95:.5;g.feedback.support.reach_margin=.1;g.feedback.support.joint_margin=.3;
 g.adaptive.speed.ref=.3;double cap=explore_speed(&g,&c,&s,CLEAR);
 if(n%125==0){g.index=(n/125)%2;g.explorer.capture_time=.2;explore_commit(&g,&c,&s,cap);}
 out[n*6]=cap;out[n*6+1]=g.explorer.candidate;out[n*6+2]=g.explorer.mode;out[n*6+3]=g.adaptive.hz;out[n*6+4]=g.adaptive.duty;out[n*6+5]=g.adaptive.height;
 }
}'''
(b/'wrapper.c').write_text(wrapper)
rows=[]
for label,src in [('locked',b),('port',Path('USER/Component/control_core/src/scheme_a'))]:
 lib=b/(label+'.so');S.run(['cc','-shared','-fPIC','-O2','-ffp-contract=off','-I'+str(src),str(b/'wrapper.c'),*[str(src/(name+'.c')) for name in names],'-lm','-o',str(lib)],check=True)
 fn=C.CDLL(str(lib.resolve())).replay;buf=(C.c_double*(4000*6))();fn(buf);rows.append(list(buf))
e=max(abs(x-y) for x,y in zip(*rows));assert e==0
print(json.dumps(dict(revision=rev,ticks=4000,max_absolute_error=e,fields=['cap','candidate','mode','hz','duty','clearance'])))
