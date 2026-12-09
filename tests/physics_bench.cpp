#include "crane/mounted.h"
#include <chrono>
#include <cstdlib>
#include <iostream>
int main(int argc,char** argv){
 int steps=argc>1?std::max(1,std::atoi(argv[1])):600;
 MountedCrane crane;
 if(argc>2)crane.sys.GetSolver()->AsIterative()->SetTolerance(std::atof(argv[2]));
 long long iterations=0;
 double solve=0,collision=0,setup=0,update=0,engine=0;
 auto start=std::chrono::steady_clock::now();
 for(int i=0;i<steps;i++){
  crane.tick(.0005);iterations+=crane.sys.GetSolver()->AsIterative()->GetIterations();
  solve+=crane.sys.GetTimerLSsolve();
  collision+=crane.sys.GetTimerCollision();
  setup+=crane.sys.GetTimerLSsetup()+crane.sys.GetTimerSetup();
  update+=crane.sys.GetTimerUpdate();engine+=crane.sys.GetTimerStep();
 }
 double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
 std::cout<<"steps="<<steps<<" wall_ms="<<elapsed<<" ms_per_step="<<elapsed/steps
 <<" avg_iterations="<<double(iterations)/steps<<" solve_ms="<<1000*solve<<" collision_ms="<<1000*collision<<" setup_ms="<<1000*setup
 <<" update_ms="<<1000*update<<" engine_ms="<<1000*engine
 <<" cable_error_m="<<crane.peakCableError<<" track_error_m="<<crane.peakError<<"\n";
}
