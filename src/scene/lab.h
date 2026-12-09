#pragma once
#include "coupling/coupling.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/solver/ChIterativeSolver.h"
#include <algorithm>
#include <memory>
#include <vector>
using namespace chrono;
using physics::Vec;
struct Block {std::shared_ptr<ChBody> body;Vec half;};
struct Lab {
 ChSystemNSC sys;
 physics::Ball ball;
 std::shared_ptr<ChBody> boom,ground;
 std::vector<Block> blocks;
 double time=0,tension=0,peakError=0,peakImpulse=0;
 double length=3, lengthRate=0, motor=0;
 int contacts=0;
 Lab(){
  sys.SetNumThreads(1,1,1);
  sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
  sys.SetGravitationalAcceleration({0,-9.81,0});
  sys.SetSolverType(ChSolver::Type::PSOR);
  sys.GetSolver()->AsIterative()->SetMaxIterations(80);
  auto mat=std::make_shared<ChContactMaterialNSC>();
  mat->SetFriction(.65f);mat->SetRestitution(.05f);
  auto floor=std::make_shared<ChBodyEasyBox>(40,1,30,1000,false,true,mat);
  floor->SetPos({0,-.5,0});floor->SetFixed(true);sys.AddBody(floor);ground=floor;
  boom=std::make_shared<ChBodyEasyBox>(5,.35,.35,800,false,false);
  boom->SetPos({-3,3.8,0});boom->SetRot(QuatFromAngleZ(.6));sys.AddBody(boom);
  auto pivot=boom->TransformPointLocalToParent({-2.5,0,0});
  auto hinge=std::make_shared<ChLinkLockRevolute>();
  hinge->Initialize(ground,boom,ChFrame<>(pivot,QUNIT));sys.AddLink(hinge);
  Vec tip=coupling::pv(boom->TransformPointLocalToParent({2.5,0,0}));

  ball.position=tip+Vec{-2.4,-1.8,0};ball.mass=500;
  for(int y=0;y<4;y++)for(int z=0;z<6;z++){
   auto b=std::make_shared<ChBodyEasyBox>(.72,.72,.72,500,false,true,mat);
   b->SetPos({.9,.365+y*.735,(z-2.5)*.735});sys.AddBody(b);
   blocks.push_back({b,{.36,.36,.36}});
  }
 }
 Vec tip()const{return coupling::pv(boom->TransformPointLocalToParent({2.5,0,0}));}
 void tick(double h){
  double oldLength=length;
  length=std::clamp(length+lengthRate*h,1.5,4.5);
  double actualRate=(length-oldLength)/h;
  ball.velocity=ball.velocity+Vec{0,-9.81*h,0};
  contacts=0;tension=0;
  for(int it=0;it<8;it++){
   tension+=coupling::cable(ball,*boom,{2.5,0,0},length,actualRate,h);
   for(auto& b:blocks){
    double j=coupling::sphereBox(ball,.65,*b.body,b.half,it==0?.1:0);
    if(j>0){contacts++;peakImpulse=std::max(peakImpulse,j);}
   }
  }
  if(ball.position.y<.65&&ball.velocity.y<0){ball.velocity.y*=-.1;contacts++;}
  double angle=std::atan2(boom->GetRot().GetAxisX().y(),boom->GetRot().GetAxisX().x());
  double torque=std::clamp(240000*(.6-angle)-24000*boom->GetAngVelParent().z()+motor,-135000.0,135000.0);
  boom->EmptyAccumulators();boom->AccumulateTorque({0,0,torque},false);
  sys.DoStepDynamics(h);
  ball.position=ball.position+ball.velocity*h;
  time+=h;peakError=std::max(peakError,std::max(0.0,(ball.position-tip()).norm()-length));
 }
};
