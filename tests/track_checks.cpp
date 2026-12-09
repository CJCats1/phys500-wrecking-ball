#include "track/rig.h"
#include <iostream>
int main(){
 TrackRig rig;
 if(rig.closure()>1e-10)return 1;
 rig.command=1;
 for(int i=0;i<1200;i++)rig.tick(1.0/600);
 double speed=rig.sprocket->GetAngVelParent().z();
 std::cout<<"time_s="<<rig.time<<" links="<<rig.shoes.size()<<" peak_pin_error_m="<<rig.peakError
 <<" belt_speed_m_s="<<rig.beltSpeed()<<" sprocket_rad_s="<<speed<<" drive_work_J="<<rig.work<<"\n";
 if(!std::isfinite(speed)||speed<=0||rig.beltSpeed()>=-.01||rig.peakError>.02)return 1;
 double coastEnergy=rig.energy(),coastWork=rig.work;
 rig.command=0;
 for(int i=0;i<600;i++)rig.tick(1.0/600);
 std::cout<<"coast_belt_speed_m_s="<<rig.beltSpeed()<<"\n";
 std::cout<<"coast_energy_change_J="<<rig.energy()-coastEnergy<<" coast_work_J="<<rig.work-coastWork<<"\n";
 if(rig.work>coastWork+1e-8||rig.energy()-coastEnergy>rig.work-coastWork+500)return 1;
 rig.command=-1;
 for(int i=0;i<3000;i++)rig.tick(1.0/600);
 std::cout<<"reverse_belt_speed_m_s="<<rig.beltSpeed()<<" peak_pin_error_m="<<rig.peakError<<"\n";
 if(rig.beltSpeed()<=.01||rig.peakError>.02)return 1;
 for(auto& s:rig.shoes)if(!std::isfinite(s.body->GetPos().Length()))return 1;
}
