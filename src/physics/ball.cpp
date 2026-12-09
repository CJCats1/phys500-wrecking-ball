#include "physics/ball.h"
#include <stdexcept>
namespace physics {
void Ball::advance(double dt,Vec force){
 if(dt<=0||mass<=0)throw std::invalid_argument("positive dt and mass required");
 velocity=velocity+(force*(1/mass)+Vec{0,-9.81,0})*dt;
 position=position+velocity*dt;
}
void Ball::impulse(Vec j){if(mass<=0)throw std::invalid_argument("positive mass required");velocity=velocity+j*(1/mass);}
double cable(Ball& b,Vec a,Vec av,double l,double rate,double dt){
 if(l<=0||dt<=0)throw std::invalid_argument("positive length and dt required");
 Vec d=b.position-a; double r=d.norm();
 if(r<l||r<1e-12)return 0;
 Vec n=d*(1/r);
 double outward=(b.velocity-av).dot(n)-rate;
 double j=b.mass*std::fmax(0.0,outward);
 b.impulse(n*(-j));
 b.position=a+n*l;
 return j/dt;
}
}
