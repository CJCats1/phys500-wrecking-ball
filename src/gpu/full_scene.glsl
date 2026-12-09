#version 430
layout(local_size_x=64) in;
struct Rigid {vec4 p;vec4 q;vec4 v;vec4 w;vec4 size;vec4 invI;vec4 oldp;vec4 oldq;};
struct Node {vec4 p;vec4 old;};
layout(std430,binding=0) buffer Bodies {Rigid b[];};
layout(std430,binding=1) buffer Corrections {vec4 correction[];};
layout(std430,binding=2) readonly buffer BeltIn {Node n[];};
layout(std430,binding=3) writeonly buffer BeltOut {Node next[];};
layout(std430,binding=4) buffer State {vec4 targets;vec4 force;vec4 torque;vec4 metrics;vec4 diagnostics;};
uniform int phase;
uniform vec2 drive;
uniform vec3 actuate;
uniform float h;
uniform int doublePendulum=0;
uniform int houseMode=0;
struct PanelJoint {vec4 local;vec4 relative;vec4 info;};
layout(std430,binding=8) buffer PanelConnections {PanelJoint panelJoints[];};
int panelRoot(int body){for(int k=0;k<24;k++){if(body<5||body>=28||panelJoints[body-4].info.y==0)break;body=int(panelJoints[body-4].info.x);}return body;}
int bodyCount(){return 28+doublePendulum;}
bool sphere(int i){return i==3||(doublePendulum!=0&&i==28);}
const float REST=(6.4+2.0*3.14159265*0.83)/128.0;
vec4 mul(vec4 a,vec4 c){return vec4(a.w*c.xyz+c.w*a.xyz+cross(a.xyz,c.xyz),a.w*c.w-dot(a.xyz,c.xyz));}
vec4 conjugate(vec4 q){return vec4(-q.xyz,q.w);}
vec3 rotate(vec4 q,vec3 v){return v+2.0*cross(q.xyz,cross(q.xyz,v)+q.w*v);}
vec4 spin(vec4 q,vec3 r){return normalize(q+0.5*mul(vec4(r,0),q));}
vec4 angle(vec3 axis,float a){return vec4(axis*sin(a*0.5),cos(a*0.5));}
vec3 world(int i,vec3 p){return b[i].p.xyz+rotate(b[i].q,p);}
vec3 inertia(int i,vec3 x){return rotate(b[i].q,rotate(conjugate(b[i].q),x)*b[i].invI.xyz);}
float weight(int i,vec3 r,vec3 axis){return b[i].p.w+dot(cross(r,axis),inertia(i,cross(r,axis)));}
vec3 axis(int i,int k){return rotate(b[i].q,k==0?vec3(1,0,0):(k==1?vec3(0,1,0):vec3(0,0,1)));}
float extent(int i,vec3 v){return dot(abs(rotate(conjugate(b[i].q),v)),b[i].size.xyz);}
vec3 support(int i,vec3 v){vec3 d=rotate(conjugate(b[i].q),v);return world(i,b[i].size.xyz*vec3(d.x>0.0001?1:(d.x<-.0001?-1:0),d.y>0.0001?1:(d.y<-.0001?-1:0),d.z>0.0001?1:(d.z<-.0001?-1:0)));}
bool contact(int i,int j,out vec3 normal,out vec3 point,out float depth){
 if(sphere(i)&&sphere(j)){
  vec3 delta=b[i].p.xyz-b[j].p.xyz;float distance=length(delta);
  depth=b[i].size.x+b[j].size.x-distance;if(depth<=0)return false;
  normal=distance>1e-7?delta/distance:vec3(1,0,0);
  point=(b[i].p.xyz-normal*b[i].size.x+b[j].p.xyz+normal*b[j].size.x)*.5;return true;
 }
 if(sphere(i)||sphere(j)){
  bool firstSphere=sphere(i);int sphere=firstSphere?i:j,box=firstSphere?j:i;
  vec3 local=rotate(conjugate(b[box].q),b[sphere].p.xyz-b[box].p.xyz);
  vec3 closest=clamp(local,-b[box].size.xyz,b[box].size.xyz),d=local-closest;
  float l=length(d);depth=b[sphere].size.x-l;if(depth<=0)return false;
  if(l<0.00001){vec3 gaps=b[box].size.xyz-abs(local);int k=gaps.x<gaps.y?(gaps.x<gaps.z?0:2):(gaps.y<gaps.z?1:2);d=vec3(0);d[k]=local[k]>=0?1:-1;closest=local;closest[k]=d[k]*b[box].size[k];depth=b[sphere].size.x+gaps[k];l=1;}
  normal=rotate(b[box].q,d/l)*(i==sphere?1:-1);point=world(box,closest);return true;
 }
 if(length(b[i].p.xyz-b[j].p.xyz)>length(b[i].size.xyz)+length(b[j].size.xyz))return false;
 vec3 delta=b[i].p.xyz-b[j].p.xyz;depth=1e20;normal=vec3(0,1,0);
 for(int k=0;k<15;k++){
  vec3 a=k<3?axis(i,k):(k<6?axis(j,k-3):cross(axis(i,(k-6)/3),axis(j,(k-6)%3)));
  float l=length(a);if(l<0.0001)continue;a/=l;
  float overlap=extent(i,a)+extent(j,a)-abs(dot(delta,a));if(overlap<=0)return false;
  if(overlap<depth){depth=overlap;normal=dot(delta,a)>=0?a:-a;}
 }
 point=(support(i,-normal)+support(j,normal))*0.5;return true;
}
// Motion of the material point currently at r, over this substep.
vec3 displacement(int i,vec3 r){
 vec3 local=rotate(conjugate(b[i].q),r);
 return b[i].p.xyz+r-(b[i].oldp.xyz+rotate(b[i].oldq,local));
}
vec3 frictionImpulse(int i,int j,vec3 ri,vec3 rj,vec3 normal,float normalLambda){
 vec3 relative=displacement(i,ri)-(j>=0?displacement(j,rj):vec3(0));
 vec3 tangent=relative-normal*dot(relative,normal);float distance=length(tangent);
 if(distance<1e-8)return vec3(0);tangent/=distance;
 float inverseWeight=weight(i,ri,tangent)+(j>=0?weight(j,rj,tangent):0);
 float required=distance/(inverseWeight+1e-8);
 // Static grip when the full correction lies in the friction cone;
 // otherwise dynamic friction opposes sliding without gluing contacts.
 float magnitude=required<=.85*normalLambda?required:min(required,.65*normalLambda);
 return -tangent*magnitude;
}
void projectPair(int a,int c,vec3 la,vec3 lc,float cable){
 vec3 pa=world(a,la),pc=world(c,lc),d=pc-pa;float l=length(d);
 if(l<1e-7)return;float error=cable>0?max(0,l-cable):l;if(error<=0)return;
 vec3 nrm=d/l,ra=pa-b[a].p.xyz,rc=pc-b[c].p.xyz;
 float lambda=error/(weight(a,ra,nrm)+weight(c,rc,nrm)+0.000001);
 vec3 impulse=nrm*lambda*0.8;
 b[a].p.xyz+=impulse*b[a].p.w;b[c].p.xyz-=impulse*b[c].p.w;
 b[a].q=spin(b[a].q,inertia(a,cross(ra,impulse)));
 b[c].q=spin(b[c].q,inertia(c,cross(rc,-impulse)));
}
void orient(int a,int c,vec4 relative){
 vec4 error=mul(mul(b[a].q,relative),conjugate(b[c].q));if(error.w<0)error=-error;
 vec3 rot=error.xyz*2.0;float wa=dot(b[a].invI.xyz,vec3(1)),wc=dot(b[c].invI.xyz,vec3(1));
 b[a].q=spin(b[a].q,-rot*wa/(wa+wc)*0.6);
 b[c].q=spin(b[c].q,rot*wc/(wa+wc)*0.6);
}
void main(){
 uint id=gl_GlobalInvocationID.x;int i=int(id);
 if(phase==14){
  if(i!=0||houseMode==0)return;
  for(int child=5;child<28;child++){
   int k=child-4;if(panelJoints[k].info.y==0)continue;int parent=int(panelJoints[k].info.x);
   vec3 offset=world(parent,panelJoints[k].local.xyz)-b[child].p.xyz;
   vec4 error=mul(mul(b[parent].q,panelJoints[k].relative),conjugate(b[child].q));
   panelJoints[k].info.z=max(panelJoints[k].info.z,length(offset));panelJoints[k].info.w=max(panelJoints[k].info.w,length(error.xyz)*2);
   if(length(offset)>.04||length(error.xyz)*2>.12||correction[2*child+1].w>20||correction[2*parent+1].w>20){panelJoints[k].info.y=0;continue;}
   projectPair(parent,child,panelJoints[k].local.xyz,vec3(0),0);
   orient(parent,child,panelJoints[k].relative);
  }return;
 }
 if(phase==5){
  if(i!=0)return;
  targets.x=clamp(targets.x+actuate.x*0.3*h,0.25,1.25);
  targets.y+=actuate.y*0.4*h;targets.y=atan(sin(targets.y),cos(targets.y));
  targets.z=clamp(targets.z+actuate.z*0.5*h,doublePendulum!=0?2.4:2.0,5.0);
  force=vec4(0);torque=vec4(0);int contacts=0;
  for(int k=0;k<256;k++){
   float side=k<128?-1.3:1.3;
   vec3 local=vec3(n[k].p.x,n[k].p.y-0.10,side),r=rotate(b[0].q,local);
   if(b[0].p.y+r.y>0.13)continue;
   vec3 ex=axis(0,0),ez=axis(0,2);
   vec3 v=b[0].v.xyz+cross(b[0].w.xyz,r)+ex*(n[k].p.x-n[k].old.x)/h;
   vec3 f=-450.0*dot(v,ex)*ex-120.0*dot(v,ez)*ez;f.y=0;
   float cap=800;f*=min(1.0,cap/max(length(f),0.0001));
   force.xyz+=f;torque.xyz+=cross(r,f);contacts++;
  }
  metrics.z=float(contacts);metrics.w+=h;return;
 }
 if(phase==6||phase==7){
  if(i>=256)return;uint base=id/128u*128u;vec2 p=n[id].p.xy;next[id]=n[id];
  if(phase==6){
   vec2 v=(p-n[id].old.xy)*0.999;
   for(int w=0;w<2;w++){
    vec2 d=p-vec2(w==0?-1.6:1.6,0);float r=length(d);
    if(abs(r-.8)<.06){vec2 t=vec2(-d.y,d.x)/max(r,.0001);float speed=i<128?drive.x:drive.y;v+=t*(speed*h-dot(v,t))*.04;}
   }
   next[id].old=n[id].p;p+=v+vec2(0,-9.81)*h*h;
  }else{
   vec2 correction=vec2(0);
   for(int k=-1;k<=1;k+=2){uint j=base+uint((int(id-base)+k+128)%128);vec2 d=n[j].p.xy-p;float l=length(d);correction+=.4*(l-REST)*d/max(l,.00001);}
   p+=correction;
  }
  for(int w=0;w<2;w++){vec2 c=vec2(w==0?-1.6:1.6,0),d=p-c;float l=length(d);if(l<.8)p=c+.8*d/max(l,.0001);}
  vec3 local=vec3(p.x,p.y-.10,i<128?-1.3:1.3);float height=world(0,local).y;
  if(height<.035&&axis(0,1).y>.3)p.y+=(.035-height)/axis(0,1).y;
  next[id].p=vec4(p,0,0);return;
 }
 if(i>=bodyCount())return;
 if(phase==0){
  b[i].oldp=b[i].p;b[i].oldq=b[i].q;
  b[i].v.xyz+=vec3(0,-9.81,0)*h;
  if(i==0){b[i].v.xyz+=force.xyz*b[i].p.w*h;b[i].w.xyz+=inertia(i,torque.xyz)*h;}
  b[i].p.xyz+=b[i].v.xyz*h;b[i].q=spin(b[i].q,b[i].w.xyz*h);return;
 }
 if(phase==1){
  vec3 dp=vec3(0),dr=vec3(0);float ballBlockDepth=0,impactEnergy=0;
  // Floor contact at the lowest support point.
  vec3 point=sphere(i)?b[i].p.xyz-vec3(0,b[i].size.x,0):support(i,vec3(0,-1,0));
  if(point.y<0){vec3 r=point-b[i].p.xyz,nrm=vec3(0,1,0);float lambda=min(-point.y,.08)/(weight(i,r,nrm)+1e-8)*.65;vec3 impulse=nrm*lambda;if(i!=0)impulse+=frictionImpulse(i,-1,r,vec3(0),nrm,lambda);dp+=impulse*b[i].p.w;dr+=inertia(i,cross(r,impulse));}
  for(int j=0;j<bodyCount();j++){
   if(i==j||(i==0&&j==1)||(i==1&&j==0)||(i==1&&j==2)||(i==2&&j==1))continue;
   if(houseMode!=0&&i>=4&&i<28&&j>=4&&j<28&&panelRoot(i)==panelRoot(j))continue;
   vec3 normal,contactPoint;float depth;
   if(!contact(i,j,normal,contactPoint,depth))continue;
   if(sphere(i)&&j>=4&&j<28)ballBlockDepth=max(ballBlockDepth,depth);
   vec3 ri=contactPoint-b[i].p.xyz,rj=contactPoint-b[j].p.xyz;
   if(houseMode!=0&&i>=4&&i<28&&sphere(j)){
    vec3 relative=b[i].v.xyz+cross(b[i].w.xyz,ri)-b[j].v.xyz-cross(b[j].w.xyz,rj);
    float closing=max(0,-dot(relative,normal));
    impactEnergy=max(impactEnergy,.5*closing*closing/(weight(i,ri,normal)+weight(j,rj,normal)+1e-8));
   }
   float lambda=min(depth,.08)*.45/(weight(i,ri,normal)+weight(j,rj,normal)+1e-8);
   vec3 impulse=normal*lambda;impulse+=frictionImpulse(i,j,ri,rj,normal,lambda);dp+=impulse*b[i].p.w;dr+=inertia(i,cross(ri,impulse));
  }
  correction[2*i]=vec4(dp,ballBlockDepth);correction[2*i+1]=vec4(dr,impactEnergy);return;
 }
 if(phase==2){if(i==3){float contactDepth=max(correction[6].w,doublePendulum!=0?correction[56].w:0);if(contactDepth>0){diagnostics.x+=1;diagnostics.y=max(diagnostics.y,contactDepth);}}
  b[i].p.xyz+=correction[2*i].xyz;b[i].q=spin(b[i].q,correction[2*i+1].xyz);return;}
 if(phase==3){
  if(i!=0)return;
  orient(0,1,angle(vec3(0,1,0),targets.y));
  orient(1,2,angle(vec3(0,0,1),targets.x));
  projectPair(0,1,vec3(-.3,.8,0),vec3(0,-.6,0),0);
  projectPair(1,2,vec3(.8,.25,0),vec3(-2.5,0,0),0);
  projectPair(2,3,vec3(2.5,0,0),vec3(0),targets.z*(doublePendulum!=0?.55:1));
  if(doublePendulum!=0)projectPair(3,28,vec3(0),vec3(0),targets.z*.45);
  return;
 }
 if(phase==4){
  b[i].v.xyz=(b[i].p.xyz-b[i].oldp.xyz)/h;
  vec4 dq=mul(b[i].q,conjugate(b[i].oldq));if(dq.w<0)dq=-dq;
  b[i].w.xyz=2.0*dq.xyz/h;
  float lowest=b[i].p.y-(sphere(i)?b[i].size.x:extent(i,vec3(0,1,0)));
  if(lowest<.025&&i==0)b[i].v.xz*=.999;
  b[i].v.xyz*=.9998;b[i].w.xyz*=.999;
  if(i==0){metrics.x=max(length(world(0,vec3(-.3,.8,0))-world(1,vec3(0,-.6,0))),length(world(1,vec3(.8,.25,0))-world(2,vec3(-2.5,0,0))));metrics.y=max(0,length(world(2,vec3(2.5,0,0))-b[3].p.xyz)-targets.z*(doublePendulum!=0?.55:1));if(doublePendulum!=0)metrics.y=max(metrics.y,max(0,length(b[3].p.xyz-b[28].p.xyz)-targets.z*.45));}
 }
}
