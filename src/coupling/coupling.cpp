#include "coupling/coupling.h"
#include <algorithm>
using namespace chrono;
namespace coupling {
ChVector3d cv(Vec a){return{a.x,a.y,a.z};}
Vec pv(ChVector3d a){return{a.x(),a.y(),a.z()};}
double inverseMass(ChBody& b,Vec p,Vec n){
 if(b.IsFixed())return 0;
 auto r=cv(p)-b.GetPos(),nn=cv(n);
 auto local=b.TransformDirectionParentToLocal(Vcross(r,nn));
 ChVector3d iw(b.GetInertia().inverse()*local.eigen());
 return 1/b.GetMass()+Vdot(local,iw);
}
void impulse(ChBody& b,Vec p,Vec j){
 if(b.IsFixed())return;
 b.SetPosDt(b.GetPosDt()+cv(j)/b.GetMass());
 auto torque=b.TransformDirectionParentToLocal(Vcross(cv(p)-b.GetPos(),cv(j)));
 ChVector3d dw(b.GetInertia().inverse()*torque.eigen());
 b.SetAngVelLocal(b.GetAngVelLocal()+dw);
}
double cable(Ball& b,ChBody& s,Vec local,double l,double rate,double dt){
 Vec a=pv(s.TransformPointLocalToParent(cv(local))),d=b.position-a;
 double r=d.norm(); if(r<1e-10)return 0;
 Vec n=d*(1/r),av=pv(s.PointSpeedLocalToParent(cv(local)));
 double v=(b.velocity-av).dot(n)-rate;
 if(r+dt*v<l)return 0;
 double j=std::max(0.0,(v+(r-l)/dt)/(1/b.mass+inverseMass(s,a,n)));
 b.impulse(n*(-j));impulse(s,a,n*j);
 return j/dt;
}
double sphereBox(Ball& b,double radius,ChBody& box,Vec half,double e){
 Vec q=pv(box.TransformPointParentToLocal(cv(b.position)));
 Vec c{std::clamp(q.x,-half.x,half.x),std::clamp(q.y,-half.y,half.y),std::clamp(q.z,-half.z,half.z)};
 Vec d=q-c; double dist=d.norm();
 if(dist>=radius)return 0;
 if(dist<1e-10){
  double gaps[]={half.x-std::abs(q.x),half.y-std::abs(q.y),half.z-std::abs(q.z)};
  int k=std::min_element(gaps,gaps+3)-gaps;
  Vec n{}; if(k==0){n.x=q.x>=0?1:-1;c.x=n.x*half.x;}
  if(k==1){n.y=q.y>=0?1:-1;c.y=n.y*half.y;}
  if(k==2){n.z=q.z>=0?1:-1;c.z=n.z*half.z;} d=n;dist=1;
 }
 Vec n=pv(box.TransformDirectionLocalToParent(cv(d*(1/dist))));
 Vec p=pv(box.TransformPointLocalToParent(cv(c)));
 Vec v=pv(box.PointSpeedLocalToParent(cv(c)));
 double closing=(b.velocity-v).dot(n);
 if(closing>=0)return 0;
 double j=-(1+e)*closing/(1/b.mass+inverseMass(box,p,n));
 b.impulse(n*j);impulse(box,p,n*(-j));
 return j;
}
}
