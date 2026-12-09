#include "physics/ball.h"
#include <iostream>
#include <stdexcept>
using namespace physics;
void check(bool ok,const char* name){if(!ok)throw std::runtime_error(name);std::cout<<"PASS "<<name<<"\n";}
int main(){
 Ball b; double dt=.001;
 for(int i=0;i<1000;i++)b.advance(dt,{});
 check(std::abs(b.velocity.y+9.81)<1e-10,"free-fall velocity");
 check(std::abs(b.position.y+4.905)<.005,"free-fall position first-order error");
 Ball half;
 for(int i=0;i<2000;i++)half.advance(dt/2,{});
 check(std::abs(half.position.y+4.905)<std::abs(b.position.y+4.905)*.501,"halving timestep halves free-fall position error");
 b={{0,-1,0},{0,-2,0},500};
 check(cable(b,{},{},2,0,dt)==0,"slack cable has zero tension");
 b.position={0,-2,0};
 check(cable(b,{},{},2,0,dt)>0&&std::abs(b.velocity.y)<1e-12,"taut cable arrests outward velocity");
 b.velocity={0,1,0};
 check(cable(b,{},{},2,0,dt)==0,"cable never pushes");
 Ball a{{},{1,0,0},500},target{{},{},100};
 Vec before=a.velocity*a.mass+target.velocity*target.mass;
 Vec j={-100,0,0};a.impulse(j);target.impulse(j*(-1));
 check(((a.velocity*a.mass+target.velocity*target.mass)-before).norm()<1e-12,"paired impulse momentum");
}
