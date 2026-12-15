#include "controller.hpp"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
int main(int argc,char** argv){
 if(argc!=2)return 1; Controller c(0,0,0,std::string(argv[1])+"/");
 std::string line;std::getline(std::cin,line); long k=0;
 std::cout<<std::setprecision(17);
 const char* legs[]={"fr","rr","rl","fl"};
 std::cout<<"us,stage_valid,stage,reason,observations,reacquiring,kf_vx,kf_vy,kf_vz,prior_vx,prior_vy,prior_vz,height,Pvx,Pz";
 for(auto l:legs){for(auto n:{"valid","static","conf","source","load","touch","normal","observation_us","est_vx","est_vy","est_vz","rate_bad"})
  std::cout<<","<<l<<"_"<<n;}
 std::cout<<"\n";
 while(std::getline(std::cin,line)){
  std::replace(line.begin(),line.end(),',',' ');std::istringstream s(line);
  Input a{};auto &m=a.cmd;
  s>>a.now>>m.epoch>>m.mode>>m.vx>>m.height>>m.yaw>>m.stop>>a.permit>>a.imu.us>>a.imu.valid>>a.filter.valid>>a.motor.us>>a.motor.valid;
  auto read=[&](auto &x){for(auto &v:x)s>>v;};
  read(a.filter.q);read(a.imu.gyro);read(a.filter.bias);read(a.imu.acc);
  read(a.motor.q);read(a.motor.dq);read(a.motor.feedback);read(a.previous);
  double extra;if(!s||a.now!=k++*2000||s>>extra)return 2;
  float prior[3]={c.ctx.x[3],c.ctx.x[4],c.ctx.x[5]};
  c.step(a);
  std::cout<<a.now<<","<<c.diag.valid_stages<<","<<c.diag.stage<<","<<c.out.reason<<","<<c.diag.observations<<","<<c.diag.reacquiring;
  for(auto n:c.diag.base_vel_W)std::cout<<","<<n;
  for(auto n:prior)std::cout<<","<<n;
  std::cout<<","<<c.ctx.x[2]<<","<<c.ctx.P[3][3]<<","<<c.ctx.P[2][2];
  for(int i=0;i<4;i++){
    const auto &f=c.diag.foot[i];const auto &o=f.stationary;
    std::cout<<","<<o.tag.valid<<","<<o.value<<","<<o.confidence<<","<<int(o.sources)<<","<<f.load.value<<","<<f.touch.value<<","<<f.normal_N<<","<<c.ctx.observed[i];
    for(int j=0;j<3;j++)std::cout<<","<<c.ctx.v[i][j]+prior[j];
    std::cout<<","<<bool(o.sources&8);
  }
  std::cout<<"\n";
 }
 return k?0:2;
}
