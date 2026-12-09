#include "track/rig.h"
#include <iostream>
double yaw(const TrackRig& r){auto f=r.frame->GetRot().GetAxisX();return atan2(-f.z(),f.x());}
int main(){
 std::cout<<std::unitbuf;
 TrackRig straight(true,true,true);
 for(int i=0;i<2000;i++)straight.tick(1.0/2000);
 auto start=straight.centerOfMass();double energyStart=straight.energy(),workStart=straight.work;
 std::cout<<"settled_yaw="<<yaw(straight)<<" settled_z="<<start.z()<<" energy="<<straight.energy()<<"\n";
 straight.command=straight.rightCommand=-1;
 for(int i=0;i<4000;i++)straight.tick(1.0/2000);
 auto delta=straight.centerOfMass()-start;
 std::cout<<"straight_dx_m="<<delta.x()<<" dz_m="<<delta.z()<<" yaw_rad="<<yaw(straight)
 <<" pin_error_m="<<straight.peakError<<" up_y="<<straight.frame->GetRot().GetAxisY().y()<<" energy_gain_J="<<straight.energy()-energyStart<<" source_work_J="<<straight.work-workStart<<"\n";
 if(delta.x()<.15||std::abs(delta.z())>.2||std::abs(yaw(straight))>.15||straight.peakError>.035||straight.energy()-energyStart>straight.work-workStart+1000)return 1;
 TrackRig turn(true,true,true);
 for(int i=0;i<2000;i++)turn.tick(1.0/2000);
 turn.command=-1;turn.rightCommand=1;
 for(int i=0;i<6000;i++)turn.tick(1.0/2000);
 std::cout<<"turn_yaw_rad="<<yaw(turn)<<" wheel_L="<<turn.drives[0]->GetAngVelLocal().z()<<" wheel_R="<<turn.drives[1]->GetAngVelLocal().z()<<" yaw_rate="<<turn.frame->GetAngVelParent().y()<<" pin_error_m="<<turn.peakError<<"\n";
 if(yaw(turn)>-.03||turn.peakError>.035)return 1;
 for(auto& s:turn.shoes)if(!std::isfinite(s.body->GetPos().Length()))return 1;
}
