#pragma once
#include "scene/lab.h"
#include <unordered_map>
#include <cstdlib>
#include <thread>
#include <algorithm>
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/solver/ChSolverBB.h"
#include "track/parallel_descriptor.h"
#include "track/cached_descriptor.h"
struct TrackFilter : ChCollisionSystem::BroadphaseCallback {
 std::unordered_map<ChCollisionModel*,int> shoes;
 std::vector<std::pair<ChCollisionModel*,ChCollisionModel*>> disabled;
 bool OnBroadphase(ChCollisionModel* a,ChCollisionModel* b) override {
  for(auto& p:disabled)if((p.first==a&&p.second==b)||(p.first==b&&p.second==a))return false;
  auto i=shoes.find(a),j=shoes.find(b);
  if(i==shoes.end()||j==shoes.end())return true;
  if(i->second/48!=j->second/48)return true;
  int d=std::abs(i->second-j->second);
  return d!=1&&d!=47;
 }
};
struct TrackRig {
 ChSystemNSC sys;
 std::shared_ptr<TrackFilter> collisionFilter;
 virtual ~TrackRig()=default;
 std::shared_ptr<ChBody> frame,sprocket;
 std::vector<Block> shoes;
 std::vector<std::shared_ptr<ChBody>> drives;
 std::vector<std::shared_ptr<ChBody>> wheels;
 std::vector<double> wheelRadii;
 std::vector<std::shared_ptr<ChLinkLockRevolute>> joints;
 std::vector<std::pair<ChVector3d,ChVector3d>> pins;
 double time=0,command=0,rightCommand=0,peakError=0,work=0;
 bool mobile=false,twin=false,reducedTracks=false;
 static constexpr int count=48,gearTeeth=22;
 static double gearRadius(){return (3.2/13)/(2*sin(CH_PI/gearTeeth));}
 TrackRig(bool movable=false,bool groundContact=true,bool dual=false):mobile(movable),twin(dual){
  // Keep regression runs deterministic by default; the interactive app opts in.
  int threads=1;
  if(const char* value=std::getenv("WRECKING_CPU_THREADS"))
   threads=std::clamp(std::atoi(value),1,int(std::max(1u,std::thread::hardware_concurrency())));
  sys.SetNumThreads(threads,threads,threads);sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
  sys.SetSolverType(ChSolver::Type::PSOR);sys.GetSolver()->AsIterative()->SetMaxIterations(120);
  if(twin){auto solver=std::make_shared<ChSolverBB>();solver->SetMaxIterations(120);solver->SetOmega(.8);solver->SetSharpnessLambda(1);sys.SetSolver(solver);}
  if(twin)if(const char* tolerance=std::getenv("WRECKING_SOLVER_TOLERANCE"))
   sys.GetSolver()->AsIterative()->SetTolerance(std::clamp(std::strtod(tolerance,nullptr),0.0,.01));
  if(twin&&threads>1&&(!std::getenv("WRECKING_PARALLEL_SOLVER")||std::string(std::getenv("WRECKING_PARALLEL_SOLVER"))!="0"))
   sys.SetSystemDescriptor(std::make_shared<ParallelTrackDescriptor>(threads));
  if(twin&&std::getenv("WRECKING_CACHED_SOLVER")&&std::string(std::getenv("WRECKING_CACHED_SOLVER"))=="1")
   sys.SetSystemDescriptor(std::make_shared<CachedTrackDescriptor>());
  sys.SetGravitationalAcceleration({0,-9.81,0});
  sys.SetMaxPenetrationRecoverySpeed(.05);
  auto mat=std::make_shared<ChContactMaterialNSC>();mat->SetFriction(.8f);mat->SetRestitution(0);
  if(twin){
   // The central hull fits between the two shoe loops.
   auto hull=std::make_shared<ChBodyEasyBox>(3,.45,1.8,1700/(3*.45*1.8),false,true,mat);
   hull->GetCollisionModel()->SetEnvelope(.001f);hull->GetCollisionModel()->SetSafeMargin(.001f);frame=hull;
  }else frame=std::make_shared<ChBody>();
  frame->SetFixed(!mobile);
  frame->SetPos({0,twin?1.35:.88,0});
  if(!twin){frame->SetMass(900);frame->SetInertiaXX({100,800,800});}
  sys.AddBody(frame);
  if(mobile&&groundContact){
   auto floor=std::make_shared<ChBodyEasyBox>(100,1,30,1000,false,true,mat);
   floor->GetCollisionModel()->SetEnvelope(.001f);floor->GetCollisionModel()->SetSafeMargin(.001f);
   floor->SetFixed(true);floor->SetPos({0,-.5,0});sys.AddBody(floor);
  }
  auto filter=std::make_shared<TrackFilter>();collisionFilter=filter;
  for(int side=0;side<(twin?2:1);side++){
   double z=twin?(side==0?-1.3:1.3):0;
   int base=side*count;
  // Bearings follow the frame; mobile mode has no world support constraints.
  for(double x:{-1.6,1.6}){
   bool toothed=twin&&x>0;
   double radius=twin?gearRadius()*cos(CH_PI/gearTeeth)-.065:.735;
   auto w=std::make_shared<ChBodyEasyCylinder>(ChAxis::Z,radius,.46,2200,false,true,mat);
   wheelRadii.push_back(radius);
   if(toothed){
    double phase=CH_PI/2, toothRadius=gearRadius()-.065;
    double toothMass=.16*.035*.46*2200;
    auto inertia=w->GetInertiaXX();double mass=w->GetMass();
    for(int tooth=0;tooth<gearTeeth;tooth++){
     double a=phase+tooth*CH_2PI/gearTeeth,c=cos(a),s=sin(a);
     w->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(mat,.16,.035,.46),
      ChFrame<>({toothRadius*c,toothRadius*s,0},QuatFromAngleZ(a)));
     double radial=toothMass*(.035*.035+.46*.46)/12;
     double tangent=toothMass*(.16*.16+.46*.46)/12;
     inertia+=ChVector3d(radial*c*c+tangent*s*s+toothMass*toothRadius*toothRadius*s*s,
      radial*s*s+tangent*c*c+toothMass*toothRadius*toothRadius*c*c,
      toothMass*(.16*.16+.035*.035)/12+toothMass*toothRadius*toothRadius);
     mass+=toothMass;
    }
    w->SetMass(mass);w->SetInertiaXX(inertia);
   }
   w->GetCollisionModel()->SetEnvelope(.001f);w->GetCollisionModel()->SetSafeMargin(.001f);
   w->SetPos({x,twin?.08+gearRadius():.88,z});sys.AddBody(w);wheels.push_back(w);
   auto joint=std::make_shared<ChLinkLockRevolute>();
   joint->Initialize(frame,w,ChFrame<>(w->GetPos(),QUNIT));sys.AddLink(joint);
  }
  drives.push_back(wheels.back());
  auto point=[](double s){
   const double r=.8,straight=3.2,arc=CH_PI*r;
   if(s<straight)return ChVector3d(-1.6+s,1.68,0);
   s-=straight;
   if(s<arc){double a=CH_PI/2-s/r;return ChVector3d(1.6+r*cos(a),.88+r*sin(a),0);}
   s-=arc;if(s<straight)return ChVector3d(1.6-s,.08,0);
   s-=straight;double a=-CH_PI/2-s/r;return ChVector3d(-1.6+r*cos(a),.88+r*sin(a),0);
  };
  double perimeter=6.4+1.6*CH_PI;
  auto vertex=[&](int i){
   i%=count;
   if(!twin)return point(perimeter*i/count)+ChVector3d(0,0,z);
   double pitch=3.2/13,r=gearRadius(),cy=.08+r;
   if(i<13)return ChVector3d(-1.6+i*pitch,cy+r,z);
   if(i<24){double a=CH_PI/2-(i-13)*CH_PI/11;return ChVector3d(1.6+r*cos(a),cy+r*sin(a),z);}
   if(i<37)return ChVector3d(1.6-(i-24)*pitch,.08,z);
   double a=-CH_PI/2-(i-37)*CH_PI/11;return ChVector3d(-1.6+r*cos(a),cy+r*sin(a),z);
  };
  for(int i=0;i<count;i++){
   auto a=vertex(i),b=vertex(i+1),d=b-a;
   double len=d.Length()*(twin?.73:1.0);
   auto shoe=std::make_shared<ChBodyEasyBox>(len,.12,.65,7800,false,true,mat);
   shoe->GetCollisionModel()->SetEnvelope(.001f);shoe->GetCollisionModel()->SetSafeMargin(.001f);
   shoe->SetPos((a+b)*.5);shoe->SetRot(QuatFromAngleZ(atan2(d.y(),d.x())));sys.AddBody(shoe);
   shoes.push_back({shoe,{len*.5,.06,.325}});
   filter->shoes[shoe->GetCollisionModel().get()]=base+i;
  }
  for(int i=0;i<count;i++){
   auto a=shoes[base+i].body,b=shoes[base+(i+1)%count].body;
   auto p=vertex(i+1);
   auto joint=std::make_shared<ChLinkLockRevolute>();
   joint->Initialize(a,b,ChFrame<>(p,QUNIT));sys.AddLink(joint);joints.push_back(joint);
   pins.push_back({a->TransformPointParentToLocal(p),b->TransformPointParentToLocal(p)});
  }
  }
  sprocket=drives.front();
  sys.GetCollisionSystem()->RegisterBroadphaseCallback(filter);
 }
 void useGpuTracks(){
  // Convert before mounting the crane; initialization never advances CPU tracks.
  auto links=sys.GetLinks();for(auto& link:links)sys.RemoveLink(link);
  for(auto& shoe:shoes)sys.RemoveBody(shoe.body);
  for(auto& wheel:wheels)sys.RemoveBody(wheel);
  shoes.clear();wheels.clear();drives.clear();joints.clear();pins.clear();wheelRadii.clear();
  collisionFilter->shoes.clear();reducedTracks=true;
  // With few remaining constraints, the serial descriptor avoids thread barriers.
  sys.SetSystemDescriptor(std::make_shared<ChSystemDescriptor>());
   // The GPU owns belt motion. Four frictionless hull-mounted support shapes
   // carry vertical loads in Chrono; their mass/inertia is lumped into the hull.
   auto supportMaterial=std::make_shared<ChContactMaterialNSC>();
   supportMaterial->SetFriction(0);supportMaterial->SetRestitution(0);
   double extraMass=1712;frame->SetMass(frame->GetMass()+extraMass);
   frame->SetInertiaXX(frame->GetInertiaXX()+ChVector3d(3100,6500,4400));
   for(double z:{-1.3,1.3})for(double x:{-1.6,1.6}){
    auto local=ChVector3d(x,-.47,z);
    frame->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(supportMaterial,.86,.65),ChFrame<>(local,QUNIT));
    auto visual=std::make_shared<ChBody>();
    visual->SetPos(frame->TransformPointLocalToParent(local));visual->SetRot(frame->GetRot());
    wheels.push_back(visual);wheelRadii.push_back(.8);
   }
   drives={wheels[1],wheels[3]};sprocket=drives.front();
 }
 double energy()const{
  auto e=[](const std::shared_ptr<ChBody>& b){
   auto w=b->GetAngVelLocal();
   return .5*b->GetMass()*b->GetPosDt().Length2()+.5*Vdot(w,ChVector3d(b->GetInertia()*w.eigen()))+b->GetMass()*9.81*b->GetPos().y();
  };
  double total=e(frame);if(!reducedTracks)for(auto& w:wheels)total+=e(w);
  for(auto& s:shoes)total+=e(s.body);return total;
 }
 ChVector3d centerOfMass()const{
  ChVector3d p=frame->GetPos()*frame->GetMass();double mass=frame->GetMass();
  if(!reducedTracks)for(auto& w:wheels){p+=w->GetPos()*w->GetMass();mass+=w->GetMass();}
  for(auto& s:shoes){p+=s.body->GetPos()*s.body->GetMass();mass+=s.body->GetMass();}
  return p/mass;
 }
 virtual double beltSpeed()const{
  if(shoes.empty())return 0;
  double v=0;
  for(auto& shoe:shoes)v+=Vdot(shoe.body->GetPosDt()-frame->PointSpeedLocalToParent(frame->TransformPointParentToLocal(shoe.body->GetPos())),shoe.body->GetRot().GetAxisX());
  return v/shoes.size();
 }
 double closure()const{
  double e=0;
  for(int i=0;i<int(shoes.size());i++){
   int next=(i/count)*count+(i+1)%count;
   auto a=shoes[i].body->TransformPointLocalToParent(pins[i].first);
   auto b=shoes[next].body->TransformPointLocalToParent(pins[i].second);
   e=std::max(e,(a-b).Length());
  }return e;
 }
 void applyDrive(double h){
  auto axis=frame->GetRot().GetAxisZ();
  frame->EmptyAccumulators();
  for(int side=0;side<int(drives.size());side++){
   auto drive=drives[side];
   double input=side==0?command:rightCommand;
   double omega=Vdot(drive->GetAngVelParent()-frame->GetAngVelParent(),axis);
   double torque=twin?std::clamp(input==0?-2000*omega:20000*(input*5-omega),-100000.0,100000.0):
    (mobile?std::clamp(input*4500.0-120*omega,-5000.0,5000.0):std::clamp(input*450.0-12*omega,-500.0,500.0));
   drive->EmptyAccumulators();drive->AccumulateTorque(axis*torque,false);
   frame->AccumulateTorque(axis*(-torque),false);
   work+=torque*omega*h;
  }
 }
 virtual void driveStep(double h){applyDrive(h);}
 void integrate(double h){
  sys.DoStepDynamics(h);time+=h;peakError=std::max(peakError,closure());
 }
 virtual void tick(double h){
  applyDrive(h);integrate(h);
 }
};
