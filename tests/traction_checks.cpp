#include "track/rig.h"
#include <iostream>
int main(){
 TrackRig rig(true);
 for(int i=0;i<600;i++)rig.tick(1.0/600);
 double start=rig.centerOfMass().x();double energyStart=rig.energy(),workStart=rig.work;
 rig.command=-1;
 for(int i=0;i<2400;i++)rig.tick(1.0/600);
 double dx=rig.centerOfMass().x()-start;
 std::cout<<"ground_dx_m="<<dx<<" frame_x_m="<<rig.frame->GetPos().x()
 <<" energy_change_J="<<rig.energy()-energyStart<<" incremental_work_J="<<rig.work-workStart<<" drive_work_J="<<rig.work<<" frame_speed_x="<<rig.frame->GetPosDt().x()<<" frame_y_m="<<rig.frame->GetPos().y()<<" pin_error_m="<<rig.peakError<<"\n";
 if(!std::isfinite(dx)||dx<.1||rig.peakError>.03||rig.energy()-energyStart>rig.work-workStart+500)return 1;
 rig.command=1;
 for(int i=0;i<2400;i++)rig.tick(1.0/600);
 std::cout<<"reverse_frame_speed_x_m_s="<<rig.frame->GetPosDt().x()<<" reverse_pin_error_m="<<rig.peakError<<"\n";
 if(rig.frame->GetPosDt().x()>-.05||rig.peakError>.03)return 1;
 TrackRig fine(true);
 for(int i=0;i<1200;i++)fine.tick(1.0/1200);
 double fineStart=fine.centerOfMass().x();fine.command=-1;
 for(int i=0;i<4800;i++)fine.tick(1.0/1200);
 double fineDx=fine.centerOfMass().x()-fineStart;
 std::cout<<"half_dt_ground_dx_m="<<fineDx<<" displacement_difference_m="<<std::abs(dx-fineDx)<<"\n";
 if(fineDx<=0||std::abs(dx-fineDx)>.25)return 1;
 TrackRig coast(true);
 double coastStart=coast.centerOfMass().x(),coastEnergy=coast.energy();
 for(int i=0;i<3000;i++)coast.tick(1.0/600);
 std::cout<<"unpowered_dx_m="<<coast.centerOfMass().x()-coastStart<<" unpowered_energy_change_J="<<coast.energy()-coastEnergy<<"\n";
 if(std::abs(coast.centerOfMass().x()-coastStart)>.05||coast.energy()>coastEnergy+500)return 1;
 TrackRig air(true,false);
 double airStart=air.centerOfMass().x();air.command=-1;
 for(int i=0;i<600;i++)air.tick(1.0/600);
 double airDx=air.centerOfMass().x()-airStart;
 std::cout<<"airborne_center_of_mass_dx_m="<<airDx<<"\n";
 if(std::abs(airDx)>1e-6)return 1;
}
