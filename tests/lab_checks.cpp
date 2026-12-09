#include "scene/lab.h"
#include <chrono>
#include <iostream>
int main(){
 Lab lab;
 const double dt=1.0/600;
 auto start=std::chrono::steady_clock::now();
 Vec atThree;
 for(int i=0;i<6000;i++){lab.tick(dt);if(i==1799)atThree=lab.ball.position;}
 Lab fine;
 for(int i=0;i<3600;i++)fine.tick(dt/2);
 double difference=(fine.ball.position-atThree).norm();
 std::cout<<"ball_position_difference_dt_halved_at_3s_m="<<difference<<"\n";
 if(difference>.1)return 1;
 double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
 std::cout<<"duration_s="<<lab.time<<" substep_s="<<dt<<" wall_bodies="<<lab.blocks.size()
 <<" peak_cable_error_m="<<lab.peakError<<" peak_contact_impulse_Ns="<<lab.peakImpulse<<" elapsed_ms="<<ms<<"\n";
 if(!std::isfinite(lab.ball.position.norm())||lab.peakError>.05||lab.peakImpulse<=0)return 1;
 for(auto& b:lab.blocks)if(!std::isfinite(b.body->GetPos().Length()))return 1;
}
