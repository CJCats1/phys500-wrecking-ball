#pragma once
#include "track/rig.h"

struct MountedCrane : TrackRig {
 std::shared_ptr<ChBody> cab,boom;
 std::shared_ptr<ChLinkLockRevolute> slewJoint,boomJoint;
 std::vector<Block> blocks,contactCandidates;
 physics::Ball ball;
 bool groundContact=true;
 double boomTarget=.75,slewTarget=0,boomInput=0,slewInput=0,winchInput=0;
 double length=3.5,tension=0,peakTension=0,peakCableError=0,peakContactImpulse=0,peakMountError=0;
 double boomTorque=0,slewTorque=0,actuatorWork=0,winchWork=0;
 static constexpr double ballRadius=.65;
 MountedCrane(bool ground=true,bool wall=true,bool gpuTracks=false):TrackRig(true,ground,true),groundContact(ground){
  if(gpuTracks)useGpuTracks();
  auto mat=std::make_shared<ChContactMaterialNSC>();mat->SetFriction(.65f);mat->SetRestitution(.05f);
  cab=std::make_shared<ChBodyEasyBox>(2.2,1.2,1.5,2200/(2.2*1.2*1.5),false,true,mat);
  cab->SetPos({-.3,2.3,0});prepare(cab);
  slewJoint=std::make_shared<ChLinkLockRevolute>();
  slewJoint->Initialize(frame,cab,ChFrame<>({-.3,1.7,0},QuatFromAngleX(-CH_PI/2)));sys.AddLink(slewJoint);
  boom=std::make_shared<ChBodyEasyBox>(5,.35,.35,800,false,true,mat);
  ChVector3d root=cab->TransformPointLocalToParent({.8,.25,0});
  boom->SetRot(QuatFromAngleZ(.75));
  boom->SetPos(root+boom->TransformDirectionLocalToParent({2.5,0,0}));prepare(boom);
  boomJoint=std::make_shared<ChLinkLockRevolute>();
  boomJoint->Initialize(cab,boom,ChFrame<>(root,QUNIT));
  boomJoint->LimitRz().SetActive(true);boomJoint->LimitRz().SetMin(-.5);boomJoint->LimitRz().SetMax(.5);
  sys.AddLink(boomJoint);
  collisionFilter->disabled.push_back({frame->GetCollisionModel().get(),cab->GetCollisionModel().get()});
  collisionFilter->disabled.push_back({cab->GetCollisionModel().get(),boom->GetCollisionModel().get()});
  ball.mass=500;ball.position=tip()+Vec{-1.6,-std::sqrt(length*length-1.6*1.6),0};
  if(wall)for(int y=0;y<4;y++)for(int z=0;z<6;z++){
   auto b=std::make_shared<ChBodyEasyBox>(.72,.72,.72,500,false,true,mat);
   b->SetPos({5.8,.365+y*.735,(z-2.5)*.735});prepare(b);
   blocks.push_back({b,{.36,.36,.36}});
  }
  contactCandidates.reserve(shoes.size()+blocks.size()+7);
 }
 void prepare(std::shared_ptr<ChBody> b){
  b->GetCollisionModel()->SetEnvelope(.001f);b->GetCollisionModel()->SetSafeMargin(.001f);sys.AddBody(b);
 }
 Vec tip()const{return coupling::pv(boom->TransformPointLocalToParent({2.5,0,0}));}
 double boomAngle()const{
  auto f=cab->TransformDirectionParentToLocal(boom->GetRot().GetAxisX());return atan2(f.y(),f.x());
 }
 double cabYaw()const{
  auto f=frame->TransformDirectionParentToLocal(cab->GetRot().GetAxisX());return atan2(-f.z(),f.x());
 }
 double mountError()const{
  auto a=cab->TransformPointLocalToParent({0,-.6,0})-frame->TransformPointLocalToParent({-.3,.35,0});
  auto b=boom->TransformPointLocalToParent({-2.5,0,0})-cab->TransformPointLocalToParent({.8,.25,0});
  return std::max(a.Length(),b.Length());
 }
 ChVector3d totalCenterOfMass()const{
  double baseMass=frame->GetMass();
  if(!reducedTracks)for(auto& b:wheels)baseMass+=b->GetMass();
  for(auto& b:shoes)baseMass+=b.body->GetMass();
  double mass=baseMass+cab->GetMass()+boom->GetMass()+ball.mass;
  return (centerOfMass()*baseMass+cab->GetPos()*cab->GetMass()+boom->GetPos()*boom->GetMass()+coupling::cv(ball.position)*ball.mass)/mass;
 }
 virtual double extraBallContacts(double restitution){return 0;}
 void resetInputs(){command=rightCommand=boomInput=slewInput=winchInput=0;}
 void tick(double h) override {
  boomTarget=std::clamp(boomTarget+boomInput*.3*h,.25,1.25);
  slewTarget=std::atan2(std::sin(slewTarget+slewInput*.4*h),std::cos(slewTarget+slewInput*.4*h));
  double oldLength=length;length=std::clamp(length+winchInput*.5*h,2.0,5.0);
  double rate=(length-oldLength)/h;
  ball.velocity=ball.velocity+Vec{0,-9.81*h,0};
  // Conservative bounding spheres only select candidates; OBB response resolves contacts.
  contactCandidates.clear();
  auto add=[&](std::shared_ptr<ChBody> b,Vec half){
   Vec d=ball.position-coupling::pv(b->GetPos());double r=half.norm()+ballRadius+.01;
   if(d.dot(d)<=r*r)contactCandidates.push_back({b,half});
  };
  add(frame,{1.5,.225,.9});add(cab,{1.1,.6,.75});add(boom,{2.5,.175,.175});
  for(auto& b:blocks)add(b.body,b.half);
  for(auto& b:shoes)add(b.body,b.half);
  // Explicit OBB wheel proxies for custom-ball contact; Chrono uses cylinders/teeth for machinery.
  if(!reducedTracks)for(int i=0;i<int(wheels.size());i++)add(wheels[i],{wheelRadii[i],wheelRadii[i],.23});
  tension=0;
  for(int it=0;it<8;it++){
   tension+=coupling::cable(ball,*boom,{2.5,0,0},length,rate,h);
   peakContactImpulse=std::max(peakContactImpulse,extraBallContacts(it==0?.1:0));
   for(auto& c:contactCandidates){
    double j=coupling::sphereBox(ball,ballRadius,*c.body,c.half,it==0?.1:0);
    peakContactImpulse=std::max(peakContactImpulse,j);
   }
  }
  if(groundContact&&ball.position.y+h*ball.velocity.y<ballRadius){
   double stop=(ballRadius-ball.position.y)/h;
   ball.velocity.y=std::max(stop,ball.position.y<=ballRadius?-.1*ball.velocity.y:stop);
  }
  peakTension=std::max(peakTension,tension);winchWork-=tension*rate*h;
  driveStep(h);
  cab->EmptyAccumulators();boom->EmptyAccumulators();
  auto yawAxis=frame->GetRot().GetAxisY(),boomAxis=cab->GetRot().GetAxisZ();
  double yawRate=Vdot(cab->GetAngVelParent()-frame->GetAngVelParent(),yawAxis);
  double boomRate=Vdot(boom->GetAngVelParent()-cab->GetAngVelParent(),boomAxis);
  double yawError=atan2(sin(slewTarget-cabYaw()),cos(slewTarget-cabYaw()));
  slewTorque=std::clamp(90000*yawError-18000*yawRate,-60000.0,60000.0);
  auto root=cab->TransformPointLocalToParent({.8,.25,0});
  auto gravity=ChVector3d(0,-9.81*boom->GetMass(),0);
  Vec d=ball.position-tip();double r=d.norm();
  auto cableForce=r>1e-12?coupling::cv(d*(tension/r)):VNULL;
  double feedforward=-Vdot(Vcross(boom->GetPos()-root,gravity)+Vcross(coupling::cv(tip())-root,cableForce),boomAxis);
  boomTorque=std::clamp(240000*(boomTarget-boomAngle())-24000*boomRate+feedforward,-135000.0,135000.0);
  cab->AccumulateTorque(yawAxis*slewTorque-boomAxis*boomTorque,false);
  frame->AccumulateTorque(yawAxis*(-slewTorque),false);
  boom->AccumulateTorque(boomAxis*boomTorque,false);
  actuatorWork+=(boomTorque*boomRate+slewTorque*yawRate)*h;
  integrate(h);ball.position=ball.position+ball.velocity*h;
  peakCableError=std::max(peakCableError,std::max(0.0,(ball.position-tip()).norm()-length));
  peakMountError=std::max(peakMountError,mountError());
 }
};
