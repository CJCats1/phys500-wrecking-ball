#pragma once
namespace gpu_belt {
inline const char* source=R"GLSL(#version 430
layout(local_size_x=64) in;
struct Node { vec4 p; vec4 old; };
layout(std430,binding=0) readonly buffer Input { Node a[]; };
layout(std430,binding=1) writeonly buffer Output { Node b[]; };
uniform int phase;
layout(std430,binding=2) buffer Body { vec4 pose; vec4 velocity; };
uniform vec2 drive;
uniform int twin;
uniform float h=1.0/600.0;
uniform int externalBody=0;
uniform vec3 origin,axisX,axisY,axisZ,linearLocal,angularLocal;
uniform float supportedWeight=0;
layout(std430,binding=3) buffer Traction { vec4 groundForce; vec4 groundTorque; };
vec3 localPoint(uint i){return vec3(a[i].p.x,a[i].p.y-1.47,i<128u?-1.3:1.3);}
vec3 directionWorld(vec3 v){return axisX*v.x+axisY*v.y+axisZ*v.z;}
vec3 hybridFriction(uint i){
 vec3 p=localPoint(i);
 if(supportedWeight<=0||origin.y+directionWorld(p).y>0.09)return vec3(0);
 vec2 belt=(a[i].p.xy-a[i].old.xy)/h;
 vec3 v=directionWorld(linearLocal+cross(angularLocal,p)+vec3(belt,0));
 vec3 forward=normalize(vec3(axisX.x,0,axisX.z));
 vec3 side=normalize(vec3(axisZ.x,0,axisZ.z));
 vec3 force=-240.0*dot(v,forward)*forward-160.0*dot(v,side)*side;
 float magnitude=length(force),limit=0.8*supportedWeight/64.0;
 return force*min(1.0,limit/max(magnitude,0.00001));
}
float friction(uint i){
 if(externalBody!=0)return dot(hybridFriction(i),axisX);
 if(a[i].p.y>0.245)return 0;
 float side=i<128u?-1.1:1.1;
 float slip=(a[i].p.x-a[i].old.x)/h+velocity.x-velocity.y*side;
 // Regularized Coulomb friction; fixed vertical load split across bottom nodes.
 return clamp(-slip*240.0,-110.0,110.0);
}
uniform float rest;
void main(){
 uint i=gl_GlobalInvocationID.x;
 if(phase==2){
  if(i!=0u)return;
  if(externalBody!=0){
   vec3 force=vec3(0),torque=vec3(0);float contacts=0;
   for(uint j=0u;j<256u;j++){
    vec3 f=hybridFriction(j);force+=f;torque+=cross(directionWorld(localPoint(j)),f);
    if(origin.y+directionWorld(localPoint(j)).y<=0.09)contacts+=1;
   }
   groundForce=vec4(force,contacts);groundTorque=vec4(torque,0);return;
  }
  float force=0,torque=0;
  for(uint j=0u;j<256u;j++){
   float f=friction(j),z=j<128u?-1.1:1.1;
   force+=f;torque-=z*f;
  }
  velocity.x+=force/600.0*h;
  velocity.y+=torque/900.0*h;
  velocity.xy*=vec2(0.99995,0.9998);
  pose.z+=velocity.y*h;
  pose.xy+=vec2(cos(pose.z),sin(pose.z))*velocity.x*h;
  return;
 }
 uint total=twin!=0?256u:128u;if(i>=total)return;
 uint base=(i/128u)*128u;
 vec2 p=a[i].p.xy;
 b[i]=a[i];
 if(phase==0){
  vec2 v=(p-a[i].old.xy)*0.999;
  // A prescribed wheel surface velocity drives nearby belt points.
  for(int w=0;w<2;w++){
   vec2 d=p-vec2(w==0?-1.6:1.6,1.0);
   float r=length(d);
   if(abs(r-0.8)<0.06){
    vec2 t=vec2(-d.y,d.x)/max(r,0.0001);
    float command=i<128u?drive.x:drive.y;
    v+=t*(command*h-dot(v,t))*0.04;
   }
  }
  if(twin!=0)v.x+=friction(i)/2.0*h*h;
  b[i].old=a[i].p;
  vec2 gravity=externalBody!=0?vec2(-9.81*axisX.y,-9.81*axisY.y):vec2(0,-9.81);
  p+=v+gravity*h*h;
 }else{
  vec2 correction=vec2(0);
  for(int k=-1;k<=1;k+=2){
   uint j=base+uint((int(i-base)+k+128)%128);
   vec2 d=a[j].p.xy-p;float l=length(d);
   correction+=0.5*(l-rest)*d/max(l,0.000001);
  }
  p+=correction*0.8;
 }
 // Collision projection against two fixed circular wheels and a flat floor.
 for(int w=0;w<2;w++){
  vec2 c=vec2(w==0?-1.6:1.6,1.0),d=p-c;
  float l=length(d);if(l<0.8)p=c+0.8*d/max(l,0.000001);
 }
 if(externalBody!=0){
  float worldHeight=origin.y+directionWorld(vec3(p.x,p.y-1.47,i<128u?-1.3:1.3)).y;
  if(supportedWeight>0&&axisY.y>0.2&&worldHeight<0.04)p.y+=(0.04-worldHeight)/axisY.y;
 }else p.y=max(p.y,twin!=0?0.20:0.08);
 b[i].p=vec4(p,0,0);
}
)GLSL";
}
