#include "coupling/coupling.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iostream>
#include <stdexcept>
using namespace physics;using namespace coupling;using namespace chrono;
void check(bool b,const char* s){if(!b)throw std::runtime_error(s);std::cout<<"PASS "<<s<<"\n";}
double energy(Ball& b,ChBody& s){return .5*b.mass*b.velocity.dot(b.velocity)+.5*s.GetMass()*s.GetPosDt().Length2();}
struct Swing {Vec position;double relativeEnergyError;double maxStretch;};
Swing swing(double dt){
 ChBody support;support.SetFixed(true);
 Ball b{{1,-std::sqrt(8.0),0},{},500};
 const double initial=500*9.81*b.position.y;
 double error=0,stretch=0;
 for(int i=0;i<int(std::round(5/dt));i++){
  b.velocity=b.velocity+Vec{0,-9.81*dt,0};
  coupling::cable(b,support,{},3,0,dt);
  b.position=b.position+b.velocity*dt;
  double en=.5*b.mass*b.velocity.dot(b.velocity)+b.mass*9.81*b.position.y;
  error=std::max(error,std::abs(en-initial)/std::abs(initial));
  stretch=std::max(stretch,b.position.norm()-3);
 }
 return{b.position,error,stretch};
}
int main(){
 ChSystemNSC sys;sys.SetGravitationalAcceleration({0,0,0});
 auto s=std::make_shared<ChBody>();s->SetMass(100);s->SetInertiaXX({10,10,10});sys.AddBody(s);
 Ball b{{1.1,0,0},{-2,0,0},500};
 Vec before=b.velocity*b.mass+pv(s->GetPosDt())*s->GetMass();
 double E=energy(b,*s);
 check(sphereBox(b,.7,*s,{.5,.5,.5},1)>0,"sphere-box actual contact impulse");
 check((b.velocity*b.mass+pv(s->GetPosDt())*s->GetMass()-before).norm()<1e-9,"contact linear momentum");
 check(std::abs(energy(b,*s)-E)<1e-8,"elastic central impact energy");
 check(s->GetPosDt().x()<0,"finite target mass responds");
 b={{0,-2,0},{0,-1,0},500};s->SetPosDt({0,0,0});
 before=b.velocity*b.mass;
 check(coupling::cable(b,*s,{},2,0,.001)>0,"dynamic support receives cable tension");
 check((b.velocity*b.mass+pv(s->GetPosDt())*s->GetMass()-before).norm()<1e-9,"cable pair momentum");
 check(s->GetPosDt().y()<0,"load pulls support down");
 s->SetPosDt({0,0,0});s->SetAngVelLocal({0,0,0});
 impulse(*s,{1,0,0},{0,1,0});
 check(std::abs(s->GetAngVelLocal().z()-.1)<1e-12,"off-center angular impulse uses inertia");
 auto coarse=swing(1.0/1200),fine=swing(1.0/2400),reference=swing(1.0/4800);
 check((fine.position-reference.position).norm()<(coarse.position-reference.position).norm(),"pendulum timestep convergence");
 check(fine.relativeEnergyError<.002,"pendulum energy drift below 0.2 percent over 5 seconds");
 check(fine.maxStretch<1e-5,"pendulum cable stretch below 10 micrometers");
 std::cout<<"swing dt=1/2400 relative_energy_error="<<fine.relativeEnergyError<<" max_stretch_m="<<fine.maxStretch<<" position_change_dt_halved_m="<<(fine.position-reference.position).norm()<<"\n";
 std::cout<<"Backend finite-mass impulse boundary checks passed; articulated convergence gate remains separate.\n";
}
