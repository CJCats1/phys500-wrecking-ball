#pragma once
#include <cmath>
namespace physics {
struct Vec {
 double x=0,y=0,z=0;
 Vec operator+(Vec b)const{return{x+b.x,y+b.y,z+b.z};}
 Vec operator-(Vec b)const{return{x-b.x,y-b.y,z-b.z};}
 Vec operator*(double s)const{return{x*s,y*s,z*s};}
 double dot(Vec b)const{return x*b.x+y*b.y+z*b.z;}
 double norm()const{return std::sqrt(dot(*this));}
};
struct Ball {
 Vec position,velocity;
 double mass=500;
 void advance(double dt, Vec force);
 void impulse(Vec impulse);
};
// Reference fixture only: prescribed anchor, massless tension-only cable.
double cable(Ball& ball,Vec anchor,Vec anchorVelocity,double length,double lengthRate,double dt);
}
