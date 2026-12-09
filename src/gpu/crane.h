#pragma once
#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include "crane/mounted.h"
#include "raylib.h"
#include "rlgl.h"
#include "gpu/track_shader.h"
#include <array>
#include <stdexcept>

// The GPU owns the belts and traction. Chrono owns the free chassis, crane and
// debris; frictionless support proxies transfer vertical load to the floor.
struct GpuMountedCrane : MountedCrane {
 struct Node {float p[4],old[4];};
 struct Traction {float force[4],torque[4];};
 std::array<Node,256> nodes{};
 unsigned program=0,input=0,output=0,bodyBuffer=0,tractionBuffer=0;
 Traction traction{};
 double pending=0,gpuTime=0,maxLinkError=0;
 double leftAngle=0,rightAngle=0;
 float rest=0;
 static constexpr double gpuStep=1.0/600;
 GpuMountedCrane():MountedCrane(true,true,true){
  if(rlGetVersion()!=RL_OPENGL_43)throw std::runtime_error("GPU crane requires an OpenGL 4.3 build");
  unsigned shader=rlCompileShader(gpu_belt::source,RL_COMPUTE_SHADER);
  program=rlLoadComputeShaderProgram(shader);glDeleteShader(shader);
  if(!program)throw std::runtime_error("GPU belt shader compilation failed");
  sys.GetSolver()->AsIterative()->SetMaxIterations(80);
  float perimeter=6.4f+2*PI*.83f;rest=perimeter/128;
  for(int i=0;i<128;i++){
   float s=perimeter*i/128,x,y;
   if(s<3.2f){x=-1.6f+s;y=1.83f;}
   else if((s-=3.2f)<PI*.83f){float t=PI/2-s/.83f;x=1.6f+.83f*cos(t);y=1+.83f*sin(t);}
   else if((s-=PI*.83f)<3.2f){x=1.6f-s;y=.17f;}
   else{s-=3.2f;float t=-PI/2-s/.83f;x=-1.6f+.83f*cos(t);y=1+.83f*sin(t);}
   nodes[i]={{x,y,0,0},{x,y,0,0}};nodes[i+128]=nodes[i];
  }
  float body[8]={};
  input=rlLoadShaderBuffer(sizeof(nodes),nodes.data(),RL_DYNAMIC_COPY);
  output=rlLoadShaderBuffer(sizeof(nodes),nodes.data(),RL_DYNAMIC_COPY);
  bodyBuffer=rlLoadShaderBuffer(sizeof(body),body,RL_DYNAMIC_COPY);
  tractionBuffer=rlLoadShaderBuffer(sizeof(traction),&traction,RL_DYNAMIC_COPY);
  glUseProgram(program);
  glUniform1i(location("twin"),1);glUniform1i(location("externalBody"),1);
  glUniform1f(location("rest"),rest);glUniform1f(location("h"),gpuStep);
  glUseProgram(0);
 }
 ~GpuMountedCrane() override {
  if(input)rlUnloadShaderBuffer(input);if(output)rlUnloadShaderBuffer(output);
  if(bodyBuffer)rlUnloadShaderBuffer(bodyBuffer);if(tractionBuffer)rlUnloadShaderBuffer(tractionBuffer);
  if(program)rlUnloadShaderProgram(program);
 }
 int location(const char* name)const{return glGetUniformLocation(program,name);}
 void vector(const char* name,ChVector3d value){glUniform3f(location(name),value.x(),value.y(),value.z());}
 void solveBelts(){
  glUseProgram(program);
  vector("origin",frame->GetPos());
  vector("axisX",frame->GetRot().GetAxisX());vector("axisY",frame->GetRot().GetAxisY());vector("axisZ",frame->GetRot().GetAxisZ());
  vector("linearLocal",frame->TransformDirectionParentToLocal(frame->GetPosDt()));
  vector("angularLocal",frame->GetAngVelLocal());
  glUniform2f(location("drive"),command,rightCommand);
  double mass=frame->GetMass()+cab->GetMass()+boom->GetMass()+ball.mass;
  glUniform1f(location("supportedWeight"),groundContact?mass*9.81:0);
  rlBindShaderBuffer(bodyBuffer,2);rlBindShaderBuffer(tractionBuffer,3);
  rlBindShaderBuffer(input,0);rlBindShaderBuffer(output,1);
  glUniform1i(location("phase"),2);rlComputeShaderDispatch(1,1,1);
  glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT|GL_BUFFER_UPDATE_BARRIER_BIT);
  rlReadShaderBuffer(tractionBuffer,&traction,sizeof(traction),0);
  for(int pass=0;pass<25;pass++){
   rlBindShaderBuffer(input,0);rlBindShaderBuffer(output,1);
   glUniform1i(location("phase"),pass==0?0:1);
   rlComputeShaderDispatch(4,1,1);glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
   std::swap(input,output);
  }
  glUseProgram(0);gpuTime+=gpuStep;
 }
 void driveStep(double h) override {
  // Finish any queued Raylib geometry before changing GPU programs/bindings.
  rlDrawRenderBatchActive();
  frame->EmptyAccumulators();pending+=h;
  while(pending+1e-12>=gpuStep){solveBelts();pending-=gpuStep;}
  ChVector3d force(traction.force[0],traction.force[1],traction.force[2]);
  ChVector3d torque(traction.torque[0],traction.torque[1],traction.torque[2]);
  frame->AccumulateForce(force,frame->GetPos(),false);frame->AccumulateTorque(torque,false);
  work+=(Vdot(force,frame->GetPosDt())+Vdot(torque,frame->GetAngVelParent()))*h;
  leftAngle+=command/.8*h;rightAngle+=rightCommand/.8*h;
  for(int i=0;i<4;i++){
   auto local=ChVector3d(i%2?1.6:-1.6,-.47,i<2?-1.3:1.3);
   wheels[i]->SetPos(frame->TransformPointLocalToParent(local));
   wheels[i]->SetRot(frame->GetRot()*QuatFromAngleZ(i<2?leftAngle:rightAngle));
   wheels[i]->SetAngVelParent(frame->TransformDirectionLocalToParent({0,0,(i<2?command:rightCommand)/.8}));
  }
 }
 double supportContact(physics::Ball& sphere,ChVector3d center,double restitution){
  Vec half{.86,.86,.325};
  Vec q=coupling::pv(frame->TransformPointParentToLocal(coupling::cv(sphere.position))-center);
  Vec closest{std::clamp(q.x,-half.x,half.x),std::clamp(q.y,-half.y,half.y),std::clamp(q.z,-half.z,half.z)};
  Vec delta=q-closest;double distance=delta.norm();
  if(distance>=ballRadius)return 0;
  if(distance<1e-10){
   double gaps[]={half.x-std::abs(q.x),half.y-std::abs(q.y),half.z-std::abs(q.z)};
   int k=std::min_element(gaps,gaps+3)-gaps;Vec n{};
   if(k==0){n.x=q.x>=0?1:-1;closest.x=n.x*half.x;}
   if(k==1){n.y=q.y>=0?1:-1;closest.y=n.y*half.y;}
   if(k==2){n.z=q.z>=0?1:-1;closest.z=n.z*half.z;}
   delta=n;distance=1;
  }
  auto local=center+coupling::cv(closest);
  Vec normal=coupling::pv(frame->TransformDirectionLocalToParent(coupling::cv(delta*(1/distance))));
  Vec point=coupling::pv(frame->TransformPointLocalToParent(local));
  double closing=(sphere.velocity-coupling::pv(frame->PointSpeedLocalToParent(local))).dot(normal);
  if(closing>=0)return 0;
  double j=-(1+restitution)*closing/(1/sphere.mass+coupling::inverseMass(*frame,point,normal));
  sphere.impulse(normal*j);coupling::impulse(*frame,point,normal*(-j));return j;
 }
 double extraBallContacts(double restitution) override {
  double peak=0;
  for(double z:{-1.3,1.3})for(double x:{-1.6,1.6})
   peak=std::max(peak,supportContact(ball,{x,-.47,z},restitution));
  return peak;
 }
 bool checkSupportReaction(){
  auto velocity=frame->GetPosDt(),omega=frame->GetAngVelLocal();
  physics::Ball probe;probe.mass=10;
  ChVector3d local(1.6,-.47,1.3+.325+ballRadius*.5);
  probe.position=coupling::pv(frame->TransformPointLocalToParent(local));
  probe.velocity=coupling::pv(frame->PointSpeedLocalToParent(local)-frame->GetRot().GetAxisZ()*2);
  auto previous=probe.velocity;
  double j=supportContact(probe,{1.6,-.47,1.3},.1);
  auto error=(probe.velocity-previous)*probe.mass+coupling::pv((frame->GetPosDt()-velocity)*frame->GetMass());
  frame->SetPosDt(velocity);frame->SetAngVelLocal(omega);
  return j>0&&error.norm()<1e-8;
 }
 double beltSpeed()const override {
  double speed=0;for(auto& n:nodes)if(n.p[1]<.25)speed+=(n.p[0]-n.old[0])/gpuStep;
  int count=0;for(auto& n:nodes)if(n.p[1]<.25)count++;
  return count?speed/count:0;
 }
 void readBelts(){
  glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
  rlReadShaderBuffer(input,nodes.data(),sizeof(nodes),0);maxLinkError=0;
  for(int i=0;i<256;i++){
   auto& a=nodes[i];auto& b=nodes[(i/128)*128+(i+1)%128];
   if(!std::isfinite(a.p[0])||!std::isfinite(a.p[1]))throw std::runtime_error("Nonfinite GPU belt state");
   maxLinkError=std::max(maxLinkError,double(std::abs(std::hypot(a.p[0]-b.p[0],a.p[1]-b.p[1])-rest)));
  }
 }
 void drawBelts(){
  // Segment-aligned shoes give the same visual language as the CPU crane.
  double angle;ChVector3d axis;frame->GetRot().GetAngleAxis(angle,axis);auto p=frame->GetPos();
  rlPushMatrix();rlTranslatef(p.x(),p.y(),p.z());rlRotatef(angle*RAD2DEG,axis.x(),axis.y(),axis.z());
  for(int i=0;i<256;i++){
   auto& a=nodes[i];auto& b=nodes[(i/128)*128+(i+1)%128];
   float dx=b.p[0]-a.p[0],dy=b.p[1]-a.p[1];
   rlPushMatrix();rlTranslatef((a.p[0]+b.p[0])*.5f,(a.p[1]+b.p[1])*.5f-1.47f,i<128?-1.3f:1.3f);
   rlRotatef(atan2(dy,dx)*RAD2DEG,0,0,1);
   DrawCube({0,0,0},std::hypot(dx,dy)*.94f,.07f,.65f,{65,78,92,255});
   rlPopMatrix();
  }
  rlPopMatrix();
 }
};
