#include "crane/mounted.h"
#include <iostream>
int main(){
 std::cout<<std::unitbuf;
 MountedCrane crane;
 for(int i=0;i<6000;i++)crane.tick(1.0/2000);
 std::cout<<"time_s="<<crane.time<<" boom_angle="<<crane.boomAngle()<<" cable_error_m="<<crane.peakCableError
 <<" mount_error_m="<<crane.peakMountError<<" track_error_m="<<crane.peakError<<" peak_tension_N="<<crane.peakTension
 <<" impact_Ns="<<crane.peakContactImpulse<<"\n";
 if(!std::isfinite(crane.ball.position.norm())||crane.peakCableError>.04||crane.peakMountError>.03||crane.peakError>.035
 ||std::abs(crane.boomAngle()-.75)>.15||crane.peakContactImpulse<1)return 1;
 crane.slewInput=1;crane.boomInput=1;crane.winchInput=-1;
 double oldLength=crane.length,oldAngle=crane.boomAngle();
 for(int i=0;i<1000;i++)crane.tick(1.0/2000);
 std::cout<<"slew_yaw="<<crane.cabYaw()<<" boom_angle_after_raise="<<crane.boomAngle()<<" cable_length="<<crane.length
 <<" actuator_work_J="<<crane.actuatorWork<<" winch_work_J="<<crane.winchWork<<"\n";
 if(crane.length>=oldLength||crane.boomAngle()<=oldAngle||crane.cabYaw()<.01
 ||std::abs(crane.boomTorque)>135000||std::abs(crane.slewTorque)>60000)return 1;
 crane.resetInputs();crane.command=crane.rightCommand=-1;
 double driveStart=crane.frame->GetPos().x();
 for(int i=0;i<1000;i++)crane.tick(1.0/2000);
 std::cout<<"loaded_drive_dx_m="<<crane.frame->GetPos().x()-driveStart<<" cable_error_m="<<crane.peakCableError
 <<" track_error_m="<<crane.peakError<<" mount_error_m="<<crane.peakMountError<<"\n";
 if(crane.frame->GetPos().x()-driveStart<.02||crane.peakCableError>.04||crane.peakError>.035||crane.peakMountError>.03)return 1;
 MountedCrane air(false,false);
 auto start=air.totalCenterOfMass();
 air.ball.impulse({0,0,300});coupling::impulse(*air.frame,air.ball.position,{0,0,-300});
 for(int i=0;i<1000;i++)air.tick(1.0/2000);
 auto delta=air.totalCenterOfMass()-start;
 std::cout<<"airborne_COM_dx="<<delta.x()<<" dz="<<delta.z()<<"\n";
 if(std::abs(delta.x())>1e-5||std::abs(delta.z())>1e-5)return 1;
}
