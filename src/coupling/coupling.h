#pragma once
#include "physics/ball.h"
#include "chrono/physics/ChBody.h"
namespace coupling {
using physics::Vec; using physics::Ball;
chrono::ChVector3d cv(Vec a);
Vec pv(chrono::ChVector3d a);
double inverseMass(chrono::ChBody& body,Vec point,Vec normal);
void impulse(chrono::ChBody& body,Vec point,Vec j);
// Same-step, project-owned impulse response. No ball proxy is added to Chrono.
double cable(Ball& b,chrono::ChBody& support,Vec localAnchor,double length,double rate,double dt);
double sphereBox(Ball& b,double radius,chrono::ChBody& box,Vec half,double restitution);
}
