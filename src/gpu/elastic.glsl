// Appended to the shared rigid shader declarations/helpers; no CPU force solve.
struct SoftNode {vec4 p;vec4 v;vec4 old;vec4 predicted;};
struct Hit {vec4 a;vec4 b;vec4 c;vec4 d;vec4 bodyP;vec4 bodyR;ivec4 ids;};
layout(std430,binding=5) readonly buffer SoftInput {SoftNode s[];};
layout(std430,binding=6) buffer SoftOutput {SoftNode outNode[];};
layout(std430,binding=7) buffer ContactOutput {Hit hits[];};
layout(std430,binding=1) buffer Bounds {vec4 bounds[36];uint sphereSamples;uint boxSamples;uint softSamples;uint reserved;};
uniform int cubes,substep;
uniform int pairTest=0;
uniform float compressionLoad=0;
uniform float stiffness,damping,gravityScale;
const float PITCH=.6;
int softCount(){return cubes*27;}
int sphereCount(){return cubes*96;}
int boxStart(){return sphereCount();}
int softStart(){return boxStart()+softCount()*29;}
int hitCount(){return softStart()+softCount()*cubes;}
int nodeId(ivec3 p){return p.x+3*p.y+9*p.z;}
ivec3 coord(int id){return ivec3(id%3,(id/3)%3,id/9);}
ivec3 triangle(int index){
 int face=index/8,cell=(index%8)/2,which=index%2;
 int u=cell%2,v=cell/2;ivec3 p0,p1,p2,p3;
 // Consistent outward winding on all six lattice boundary faces.
 if(face<2){int x=face==0?0:2;p0=ivec3(x,u,v);p1=ivec3(x,u+1,v);p2=ivec3(x,u+1,v+1);p3=ivec3(x,u,v+1);}
 else if(face<4){int y=face==2?0:2;p0=ivec3(u,y,v);p1=ivec3(u,y,v+1);p2=ivec3(u+1,y,v+1);p3=ivec3(u+1,y,v);}
 else{int z=face==4?0:2;p0=ivec3(u,v,z);p1=ivec3(u+1,v,z);p2=ivec3(u+1,v+1,z);p3=ivec3(u,v+1,z);}
 ivec3 t=which==0?ivec3(nodeId(p0),nodeId(p1),nodeId(p2)):ivec3(nodeId(p0),nodeId(p2),nodeId(p3));
 if(face%2==0)t=t.xzy;return t;
}
vec3 closestBary(vec3 p,vec3 a,vec3 c,vec3 d){
 vec3 ab=c-a,ac=d-a,ap=p-a;float d1=dot(ab,ap),d2=dot(ac,ap);
 if(d1<=0&&d2<=0)return vec3(1,0,0);
 vec3 bp=p-c;float d3=dot(ab,bp),d4=dot(ac,bp);if(d3>=0&&d4<=d3)return vec3(0,1,0);
 float vc=d1*d4-d3*d2;if(vc<=0&&d1>=0&&d3<=0){float v=d1/(d1-d3);return vec3(1-v,v,0);}
 vec3 cp=p-d;float d5=dot(ab,cp),d6=dot(ac,cp);if(d6>=0&&d5<=d6)return vec3(0,0,1);
 float vb=d5*d2-d1*d6;if(vb<=0&&d2>=0&&d6<=0){float w=d2/(d2-d6);return vec3(1-w,0,w);}
 float va=d3*d6-d5*d4;if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0){float w=(d4-d3)/((d4-d3)+(d5-d6));return vec3(0,1-w,w);}
 float denom=va+vb+vc;if(abs(denom)<1e-12)return vec3(1,0,0);return vec3(1-(vb+vc)/denom,vb/denom,vc/denom);
}
Hit emptyHit(){Hit r;r.a=r.b=r.c=r.d=r.bodyP=r.bodyR=vec4(0);r.ids=ivec4(-1);return r;}
bool nearCube(vec3 p,int cube,float skin){return all(greaterThanEqual(p,bounds[3*cube].xyz-vec3(skin)))&&all(lessThanEqual(p,bounds[3*cube+1].xyz+vec3(skin)));}
void receiver(inout Hit r,ivec3 ids,vec3 bary,vec3 impulse){r.ids.yzw=ids;r.b=vec4(impulse*bary.x*s[ids.x].p.w,0);r.c=vec4(impulse*bary.y*s[ids.y].p.w,0);r.d=vec4(impulse*bary.z*s[ids.z].p.w,0);}
void main(){
 int id=int(gl_GlobalInvocationID.x);
 if(phase==8){
  if(id>=softCount())return;SoftNode n=s[id];outNode[id]=n;if(n.p.w==0)return;
  vec3 f=vec3(0,-9.81*gravityScale/n.p.w,0);ivec3 p=coord(id%27);int base=id/27*27;
  for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
   if(x==0&&y==0&&z==0)continue;ivec3 q=p+ivec3(x,y,z);if(any(lessThan(q,ivec3(0)))||any(greaterThan(q,ivec3(2))))continue;
   int j=base+nodeId(q);if(pairTest!=0&&!((id==0&&j==1)||(id==1&&j==0)))continue;vec3 d=s[j].p.xyz-n.p.xyz;float lengthD=length(d);if(lengthD<1e-7)continue;
   vec3 axis=d/lengthD;float rest=PITCH*length(vec3(x,y,z));
   f+=(stiffness*(lengthD-rest)+damping*dot(s[j].v.xyz-n.v.xyz,axis))*axis;
  }
  if(p.y==2)f.y-=compressionLoad/9;
  float dt=h/8;outNode[id].v.xyz=n.v.xyz+f*n.p.w*dt;outNode[id].p.xyz=n.p.xyz+outNode[id].v.xyz*dt;
  outNode[id].predicted=outNode[id].p;
  if(substep==0)outNode[id].old=vec4(n.p.xyz,0);return;
 }
 if(phase==9){
  if(id>=cubes)return;vec3 lo=vec3(1e20),hi=vec3(-1e20);
  for(int k=0;k<27;k++){vec3 p=s[id*27+k].p.xyz;lo=min(lo,p);hi=max(hi,p);}
  bounds[id*3]=vec4(lo,0);bounds[id*3+1]=vec4(hi,0);return;
 }
 if(phase==10){
  if(id>=hitCount())return;Hit r=emptyHit();
  if(id<boxStart()){
   int face=id/2,rigid=id%2==0?3:28,cube=face/48;
   if(rigid==28&&doublePendulum==0){hits[id]=r;return;}
   float radius=b[rigid].size.x;vec3 center=b[rigid].p.xyz;
   if(!nearCube(center,cube,radius)){hits[id]=r;return;}
   ivec3 ids=triangle(face%48)+ivec3(cube*27);vec3 a=s[ids.x].p.xyz,c=s[ids.y].p.xyz,d=s[ids.z].p.xyz;
   vec3 bary=closestBary(center,a,c,d),point=a*bary.x+c*bary.y+d*bary.z,delta=center-point;float l=length(delta);
   if(l<radius&&l>1e-7){atomicMax(reserved,floatBitsToUint(radius-l));vec3 normal=delta/l,lever=point-center;float inv=dot(bary*bary,vec3(s[ids.x].p.w,s[ids.y].p.w,s[ids.z].p.w))+weight(rigid,lever,normal);
    if(inv>1e-8){vec3 impulse=normal*(radius-l)*.25/inv;r.bodyP=vec4(impulse*b[rigid].p.w,float(rigid+1));r.bodyR=vec4(inertia(rigid,cross(lever,impulse)),1);receiver(r,ids,bary,-impulse);}
   }
  }else if(id<softStart()){
   int k=(id-boxStart())/29,rigid=(id-boxStart())%29;
   if(sphere(rigid)||rigid>=28){hits[id]=r;return;}vec3 p=s[k].p.xyz,local=rotate(conjugate(b[rigid].q),p-b[rigid].p.xyz);vec3 boxHalf=b[rigid].size.xyz+vec3(.015);
   if(all(lessThan(abs(local),boxHalf))){vec3 gap=boxHalf-abs(local);int axis=gap.x<gap.y?(gap.x<gap.z?0:2):(gap.y<gap.z?1:2);vec3 nrm=vec3(0);nrm[axis]=local[axis]>=0?1:-1;nrm=rotate(b[rigid].q,nrm);
    vec3 point=p-nrm*gap[axis],lever=point-b[rigid].p.xyz;float inv=s[k].p.w+weight(rigid,lever,nrm);
    if(inv>1e-8){vec3 impulse=nrm*gap[axis]*.4/inv;r.ids.x=k;r.a=vec4(impulse*s[k].p.w,0);r.bodyP=vec4(-impulse*b[rigid].p.w,float(rigid+1));r.bodyR=vec4(inertia(rigid,cross(lever,-impulse)),2);}
   }
  }else{
   int k=(id-softStart())/cubes,cube=(id-softStart())%cubes;
   vec3 p=s[k].p.xyz;if(k/27==cube||!nearCube(p,cube,.025)){hits[id]=r;return;}
   bool inside=true,outside=false;float best=1e20;ivec3 bestIds=ivec3(0);vec3 bestBary=vec3(0),bestPoint=vec3(0);
   for(int t=0;t<48;t++){
    ivec3 ids=triangle(t)+ivec3(cube*27);vec3 a=s[ids.x].p.xyz,c=s[ids.y].p.xyz,d=s[ids.z].p.xyz;vec3 nrm=cross(c-a,d-a);float len=length(nrm);if(len<1e-7)continue;
    float signedDistance=dot(p-a,nrm/len);if(signedDistance>.025)inside=false;if(signedDistance>0)outside=true;
    vec3 bary=closestBary(p,a,c,d),q=a*bary.x+c*bary.y+d*bary.z;float distance=length(p-q);
    if(distance<best){best=distance;bestIds=ids;bestBary=bary;bestPoint=q;}
   }
   if(inside&&best<1e19&&best>1e-7){vec3 normal=normalize(outside?p-bestPoint:bestPoint-p);float penetration=outside?.025-best:best+.015;float inv=s[k].p.w+dot(bestBary*bestBary,vec3(s[bestIds.x].p.w,s[bestIds.y].p.w,s[bestIds.z].p.w));
    if(inv>1e-8&&penetration>0){vec3 impulse=normal*penetration*.3/inv;r.ids.x=k;r.a=vec4(impulse*s[k].p.w,0);receiver(r,bestIds,bestBary,-impulse);r.bodyR.w=3;}
   }
  }
  if(r.bodyR.w==1)atomicAdd(sphereSamples,1u);if(r.bodyR.w==2)atomicAdd(boxSamples,1u);if(r.bodyR.w==3)atomicAdd(softSamples,1u);
  hits[id]=r;return;
 }
 if(phase==11){
  if(id>=softCount())return;vec3 dp=vec3(0);int cube=id/27;
  // Only records from this cube's faces can target its nodes.
  for(int slot=0;slot<(doublePendulum!=0?2:1);slot++){
   int rigid=slot==0?3:28;if(!sphere(rigid))continue;if(!nearCube(b[rigid].p.xyz,cube,b[rigid].size.x))continue;
   for(int t=0;t<48;t++){Hit r=hits[cube*96+t*2+slot];if(r.ids.y==id)dp+=r.b.xyz;if(r.ids.z==id)dp+=r.c.xyz;if(r.ids.w==id)dp+=r.d.xyz;}
  }
  for(int j=0;j<29;j++)dp+=hits[boxStart()+id*29+j].a.xyz;
  for(int j=0;j<cubes;j++)if(j!=cube&&nearCube(s[id].p.xyz,j,.025))dp+=hits[softStart()+id*cubes+j].a.xyz;
  for(int other=0;other<cubes;other++){
   if(other==cube||any(greaterThan(bounds[3*other].xyz,bounds[3*cube+1].xyz+vec3(.025)))||any(lessThan(bounds[3*other+1].xyz,bounds[3*cube].xyz-vec3(.025))))continue;
   for(int k=other*27;k<(other+1)*27;k++){Hit r=hits[softStart()+k*cubes+cube];if(r.ids.y==id)dp+=r.b.xyz;if(r.ids.z==id)dp+=r.c.xyz;if(r.ids.w==id)dp+=r.d.xyz;}
  }
  outNode[id]=s[id];if(s[id].p.w>0){vec3 p=s[id].p.xyz+dp;
   if(p.y<.015){float normal=.015-p.y;p.y=.015;vec2 slip=p.xz-s[id].old.xz;float l=length(slip);p.xz-=slip*min(1.0,.65*normal/max(l,1e-8));}
   outNode[id].p.xyz=p;
  }return;
 }
 if(phase==12){
  if(id>=bodyCount())return;vec3 dp=vec3(0),dr=vec3(0);
  if(sphere(id)){int slot=id==3?0:1;for(int k=slot;k<sphereCount();k+=2){dp+=hits[k].bodyP.xyz;dr+=hits[k].bodyR.xyz;}}
  else for(int k=0;k<softCount();k++){Hit r=hits[boxStart()+k*29+id];dp+=r.bodyP.xyz;dr+=r.bodyR.xyz;}
  b[id].p.xyz+=dp;b[id].q=spin(b[id].q,dr);return;
 }
 if(phase==13){
  if(id>=softCount())return;outNode[id]=s[id];outNode[id].v.xyz=s[id].v.xyz+(s[id].p.xyz-s[id].predicted.xyz)/h;return;
 }
}
