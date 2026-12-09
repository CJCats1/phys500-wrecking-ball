#ifdef WRECKING_GPU_CRANE
#include "gpu/crane.h"
#else
#include "crane/mounted.h"
#endif
#include "raylib.h"
#include "rlgl.h"
#include "raymath.h"
#include <string>
#include <cstdio>
#include <chrono>
#include "imgui.h"
#include "rlImGui.h"
#include <memory>
void box(ChBody& b,Vec half,Color c){
 double angle;ChVector3d axis;b.GetRot().GetAngleAxis(angle,axis);auto p=b.GetPos();
 rlPushMatrix();rlTranslatef(p.x(),p.y(),p.z());rlRotatef(angle*RAD2DEG,axis.x(),axis.y(),axis.z());
 DrawCube({0,0,0},2*half.x,2*half.y,2*half.z,c);
 DrawCubeWires({0,0,0},2*half.x,2*half.y,2*half.z,BLACK);rlPopMatrix();
}
int run(int argc,char** argv){
 bool smoke=false,headless=false,verify=false,fpsBench=false;int mode=0,frames=0;
 for(int i=1;i<argc;i++){
  std::string a=argv[i];if(a=="--fps-bench"){fpsBench=true;smoke=true;}if(a=="--verify"){verify=true;smoke=true;}if(a=="--smoke")smoke=true;if(a=="--headless")headless=true;
  if(a=="--chassis")mode=1;if(a=="--single")mode=2;if(a=="--bench")mode=3;
 }
 // Headless checks retain one thread unless explicitly overridden.
 if(!headless&&!std::getenv("WRECKING_CPU_THREADS")){
#ifdef WRECKING_GPU_CRANE
  auto threads=std::string("1"); // The remaining small CPU system favors serial solves.
#else
  auto threads=std::string("1"); // This scene benchmarks faster without worker/barrier overhead.
#endif
  setenv("WRECKING_CPU_THREADS",threads.c_str(),0);
 }
#ifdef WRECKING_GPU_CRANE
 if(fpsBench){fprintf(stderr,"--fps-bench targets the separate CPU application.\n");return 2;}
 if(headless){fprintf(stderr,"GPU crane requires a display; use --verify for automated checks.\n");return 2;}
#else
 if(verify){fprintf(stderr,"--verify is available in gpu_crane.\n");return 2;}
#endif
#ifndef WRECKING_GPU_CRANE
 if(!headless){
  setenv("WRECKING_CACHED_SOLVER","1",0);
  setenv("WRECKING_SOLVER_TOLERANCE","0.0003",0);
 }
#endif
 if(!headless){
  InitWindow(1280,800,
#ifdef WRECKING_GPU_CRANE
   "PHYS 500 | GPU Tracked Wrecking-Ball Crane"
#else
   "PHYS 500 | Tracked Wrecking-Ball Crane"
#endif
  );if(!IsWindowReady())return 2;
 }
 auto create=[](int mode)->std::unique_ptr<TrackRig>{
#ifdef WRECKING_GPU_CRANE
  return std::make_unique<GpuMountedCrane>();
#endif
  if(mode==0)return std::make_unique<MountedCrane>();
  return std::make_unique<TrackRig>(mode!=3,true,mode==1);
 };
 auto rig=create(mode);bool bench=mode==3;
#ifndef WRECKING_GPU_CRANE
 if(fpsBench){double h=rig->twin?.0005:1.0/600;for(int i=0;i<int(std::round(1/h));i++)rig->tick(h);}
#endif
 if(headless){
  double h=rig->twin?1.0/2000:1.0/600;
  for(int i=0;i<int(std::round(3/h));i++)rig->tick(h);
  printf("time_s=%.3f track_error_m=%.9g\n",rig->time,rig->peakError);
  if(auto* c=dynamic_cast<MountedCrane*>(rig.get())){
   printf("cable_error_m=%.9g mount_error_m=%.9g peak_tension_N=%.9g impact_Ns=%.9g\n",c->peakCableError,c->peakMountError,c->peakTension,c->peakContactImpulse);
   return std::isfinite(c->ball.position.norm())&&c->peakCableError<.04?0:1;
  }
  return std::isfinite(rig->frame->GetPos().Length())?0:1;
 }
 SetTargetFPS(60);rlImGuiSetup(true);
 Camera3D camera{{5,3,7},{0,.8f,0},{0,1,0},40,CAMERA_PERSPECTIVE};
 bool paused=!smoke;double accumulator=0,dropped=0;
 float yaw=-.8f,pitch=.4f,distance=17;bool follow=true,ballWire=false;
 Vector3 pan={0,0,0};
#ifdef WRECKING_GPU_CRANE
 float speed=1;
 double straightDx=0,turnDelta=0,raiseStart=0,maxGpuError=0;bool haveStraight=false,haveTurn=false,haveActuation=false;
 ChVector3d driveStart;double turnStart=0;int result=verify?1:0;
#endif
#ifndef WRECKING_GPU_CRANE
 float speed=rig->twin?.1f:1.0f;
 double physicsBudget=8,actualSpeed=0;
 if(const char* value=std::getenv("WRECKING_FRAME_BUDGET_MS"))
  physicsBudget=std::clamp(std::strtod(value,nullptr),0.0,100.0);
 bool responsive=physicsBudget>0;
 int quality=std::strtod(std::getenv("WRECKING_SOLVER_TOLERANCE")?std::getenv("WRECKING_SOLVER_TOLERANCE"):"0",nullptr)>0?0:1;
 if(fpsBench){
  // Exclude physics warm-up and shader/window initialization from frame timing.
  for(int i=0;i<2;i++){BeginDrawing();ClearBackground({22,29,39,255});EndDrawing();}
 }
 auto renderStart=std::chrono::steady_clock::now();double renderSimStart=rig->time;
#endif
 while(!WindowShouldClose()){
  double elapsed=verify?1.0/60:GetFrameTime();double dt=std::min(elapsed,.1);
  if(!paused)dropped+=std::max(0.0,elapsed-dt)*speed;
  BeginDrawing();ClearBackground({22,29,39,255});rlImGuiBegin();
  ImGui::SetNextWindowSize({390,0},ImGuiCond_Always);
  ImGui::Begin("Wrecking-ball crane");
  if(ImGui::Button(paused?"Run":"Pause"))paused=!paused;
  ImGui::SameLine();bool step=ImGui::Button("Step")&&paused;
  ImGui::SameLine();if(ImGui::Button("Reset")){rig=create(mode);paused=true;accumulator=0;dropped=0;}
  ImGui::BeginDisabled(!paused);
#ifndef WRECKING_GPU_CRANE
  if(ImGui::Combo("Scene",&mode,"Tracked crane\0Two-track chassis\0Single-track ground drive\0Fixed track bench\0")){
   bench=mode==3;rig=create(mode);accumulator=0;dropped=0;speed=rig->twin?.1f:1.0f;
  }
#endif
  ImGui::EndDisabled();
  auto* crane=dynamic_cast<MountedCrane*>(rig.get());
  ImGui::Text("%s",crane?"Coupled tracked crane":(bench?"Fixed bearing bench":(rig->twin?"Dynamic two-track chassis":"Single-track ground drive")));
#ifdef WRECKING_GPU_CRANE
  auto* gpu=dynamic_cast<GpuMountedCrane*>(rig.get());
  ImGui::Text("GPU tracks | CPU crane, ball and wall");
  ImGui::Text("256 belt nodes | Link error: %.4f m",gpu->maxLinkError);
#else
  ImGui::Text("%d massive shoes / hinge pins",int(rig->shoes.size()));
#endif
  if(ImGui::TreeNode("Performance details")){
  ImGui::Text("CPU threads requested: %u",rig->sys.GetNumThreadsChrono());
  ImGui::Text("Last physics step: %.2f ms | solve %.2f ms",1000*rig->sys.GetTimerStep(),1000*rig->sys.GetTimerLSsolve());
  ImGui::Text("CPU solver: %s",dynamic_cast<CachedTrackDescriptor*>(rig->sys.GetSystemDescriptor().get())?"optimized":
   (dynamic_cast<ParallelTrackDescriptor*>(rig->sys.GetSystemDescriptor().get())?"parallel":"original"));
   ImGui::TreePop();
  }
#ifndef WRECKING_GPU_CRANE
  ImGui::BeginDisabled(!paused);
  if(ImGui::Combo("Physics quality",&quality,"Performance (faster, less precise)\0Reference (full solve)\0")){
   setenv("WRECKING_CACHED_SOLVER",quality==0?"1":"0",1);
   setenv("WRECKING_SOLVER_TOLERANCE",quality==0?"0.0003":"0",1);
   rig=create(mode);crane=dynamic_cast<MountedCrane*>(rig.get());accumulator=0;dropped=0;actualSpeed=0;
  }
  if(ImGui::IsItemHovered())ImGui::SetTooltip("Change while paused. Changing quality resets the scene.");
  ImGui::EndDisabled();
#endif
#ifndef WRECKING_GPU_CRANE
  ImGui::Text("Motor limit: %s",bench?"500 Nm":(rig->twin?"100 kNm per track":"5000 Nm"));
#else
  ImGui::Text("Track surface speed: +/-1 m/s");
#endif
  auto forward=rig->frame->GetRot().GetAxisX();
  ImGui::Text("Heading: %.1f deg",atan2(-forward.z(),forward.x())*RAD2DEG);
  ImGui::Text("Frame X: %.2f m | Speed X: %.2f m/s",rig->frame->GetPos().x(),rig->frame->GetPosDt().x());
  ImGui::Text("Skipped sim time: %.3f s | FPS: %d",dropped,GetFPS());
  ImGui::SliderFloat("Simulation speed",&speed,.1f,1.0f,"%.2fx");
#ifndef WRECKING_GPU_CRANE
  ImGui::Text("Actual simulation speed: %.2fx",actualSpeed);
  if(ImGui::Checkbox("Keep display responsive",&responsive))physicsBudget=responsive?8:0;
  if(responsive)ImGui::TextWrapped("Heavy scenes may run slower than the selected speed; skipped time is shown above.");
#endif
  ImGui::Checkbox("Follow frame",&follow);
#ifdef WRECKING_GPU_CRANE
  ImGui::Text("Time: %.2f s",rig->time);
#else
  ImGui::Text("Time: %.2f s | Pin error: %.4f m",rig->time,rig->peakError);
#endif
  ImGui::Text("Wheel speed: %.2f rad/s",rig->sprocket->GetAngVelParent().z());
  ImGui::Text("Belt speed: %.2f m/s",rig->beltSpeed());
#ifdef WRECKING_GPU_CRANE
  ImGui::Text("Ground traction work: %.1f J",rig->work);
#else
  ImGui::Text("Drive work: %.1f J",rig->work);
#endif
  ImGui::TextWrapped("Space: pause. Release keys to coast with bearing drag.");
  ImGui::TextWrapped("W/S: left track forward / reverse. I/K: right track. W+I drives straight. W+K turns. Right drag: orbit. Wheel: zoom.");
  if(crane){
   ImGui::Separator();
   float boomTarget=crane->boomTarget,slewTarget=crane->slewTarget;
   ImGui::SliderAngle("Boom target",&boomTarget,.25f*RAD2DEG,1.25f*RAD2DEG);
   ImGui::SliderAngle("Cab target",&slewTarget,-180,180);
   crane->boomTarget=boomTarget;crane->slewTarget=slewTarget;
   ImGui::Text("Boom: %.1f deg | Motor: %.1f kNm",crane->boomAngle()*RAD2DEG,crane->boomTorque/1000);
   ImGui::Text("Winch: %.2f m | Tension: %.0f N",crane->length,crane->tension);
   ImGui::Text("Cable error peak: %.4f m",crane->peakCableError);
   ImGui::Text("Impact peak: %.0f Ns",crane->peakContactImpulse);
   ImGui::Checkbox("Ball wireframe",&ballWire);
   ImGui::TextWrapped("J/L: cab left/right. U/O: boom down/up. Q/E: cable out/in. R: reset. Home: reset camera. Middle drag: pan.");
  }
#ifdef WRECKING_GPU_CRANE
  ImGui::TextWrapped("GPU belt prototype: flat ground; simplified wheel supports and ground friction. Crane and debris use the CPU physics model.");
#else
  ImGui::TextWrapped("Prototype: ideal massless cable; massive rope, tensioner, intermediate rollers and elastic cubes remain pending.");
#endif
  ImGui::End();
  if(!smoke&&!ImGui::GetIO().WantCaptureKeyboard&&!ImGui::IsAnyItemActive()&&IsWindowFocused()){
   rig->command=(IsKeyDown(KEY_W)-IsKeyDown(KEY_S))*(bench?1:-1);
   rig->rightCommand=-(IsKeyDown(KEY_I)-IsKeyDown(KEY_K));
   if(crane){
    crane->slewInput=IsKeyDown(KEY_J)-IsKeyDown(KEY_L);
    crane->boomInput=IsKeyDown(KEY_O)-IsKeyDown(KEY_U);
    crane->winchInput=IsKeyDown(KEY_Q)-IsKeyDown(KEY_E);
   }
   if(IsKeyPressed(KEY_SPACE))paused=!paused;
   if(paused&&IsKeyPressed(KEY_N))step=true;
   if(IsKeyPressed(KEY_R)){
    rig=create(mode);crane=dynamic_cast<MountedCrane*>(rig.get());paused=true;step=false;accumulator=0;dropped=0;
   }
   if(IsKeyPressed(KEY_HOME)){pan={0,0,0};yaw=-.8f;pitch=.4f;distance=mode==0?17:11;}
  }else {
   if(crane)crane->resetInputs();
   rig->command=smoke&&!crane?(bench?1:-1):0;rig->rightCommand=smoke&&!crane?-1:0;
  }
#ifndef WRECKING_GPU_CRANE
  if(fpsBench)rig->command=rig->rightCommand=-1;
#endif
  if(!paused)accumulator+=dt*speed;else accumulator=step?.01:0;
#ifdef WRECKING_GPU_CRANE
  const double h=1.0/1200;
  if(verify){
   double t=rig->time;
   if(t>=3&&!haveStraight){driveStart=rig->frame->GetPos();haveStraight=true;}
   if(t>=5&&!haveTurn){straightDx=rig->frame->GetPos().x()-driveStart.x();auto f=rig->frame->GetRot().GetAxisX();turnStart=atan2(-f.z(),f.x());haveTurn=true;}
   if(t>=7&&!haveActuation){auto f=rig->frame->GetRot().GetAxisX();double yaw=atan2(-f.z(),f.x());turnDelta=atan2(sin(yaw-turnStart),cos(yaw-turnStart));raiseStart=crane->boomAngle();haveActuation=true;}
   rig->command=t>=3&&t<7?-1:0;
   rig->rightCommand=t>=3&&t<5?-1:(t>=5&&t<7?1:0);
   crane->boomInput=t>=7?1:0;crane->slewInput=t>=7?1:0;crane->winchInput=t>=7?-1:0;
  }
#else
  const double h=rig->twin?1.0/2000:1.0/600;
#endif
#ifndef WRECKING_GPU_CRANE
  auto physicsStart=std::chrono::steady_clock::now();
  double simStart=rig->time;
#endif
  for(int n=0;accumulator+1e-12>=h&&n<200;n++){
   rig->tick(h);accumulator=std::max(0.0,accumulator-h);
#ifndef WRECKING_GPU_CRANE
   if(!paused&&responsive&&std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-physicsStart).count()>=physicsBudget)break;
#endif
  }
#ifndef WRECKING_GPU_CRANE
  if(!paused&&responsive&&accumulator>=h){
   double carry=std::fmod(accumulator,h);dropped+=accumulator-carry;accumulator=carry;
  }
  actualSpeed=paused?0:.9*actualSpeed+.1*(rig->time-simStart)/std::max(elapsed,1e-6);
#endif
#ifdef WRECKING_GPU_CRANE
  gpu=dynamic_cast<GpuMountedCrane*>(rig.get()); // Keyboard reset may replace the scene above.
  gpu->readBelts();maxGpuError=std::max(maxGpuError,gpu->maxLinkError);
#endif
  if(!ImGui::GetIO().WantCaptureMouse){
   if(IsMouseButtonDown(MOUSE_BUTTON_RIGHT)){
    auto delta=GetMouseDelta();yaw-=delta.x*.005f;pitch=Clamp(pitch+delta.y*.005f,.1f,1.3f);
   }
   if(IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)){
    auto delta=GetMouseDelta();
    pan.x-=delta.x*.015f*cosf(yaw);pan.z+=delta.x*.015f*sinf(yaw);pan.y+=delta.y*.015f;
   }
   distance=Clamp(distance-GetMouseWheelMove(),4,35);
  }
  auto focus=follow?rig->frame->GetPos():ChVector3d(0,.88,0);
  if(crane)focus+=ChVector3d(-.2,1.1,-1.7);
  focus+=ChVector3d(pan.x,pan.y,pan.z);
  camera.target={float(focus.x()),float(focus.y()),float(focus.z())};
  camera.position={camera.target.x+distance*cosf(pitch)*sinf(yaw),camera.target.y+distance*sinf(pitch),camera.target.z+distance*cosf(pitch)*cosf(yaw)};
  BeginMode3D(camera);
  if(!bench)DrawPlane({0,-.05f,0},{100,30},{39,49,58,255});
  DrawGrid(40,1);
  DrawLine3D({-50,.01f,0},{50,.01f,0},{165,85,65,255});
  if(!bench)box(*rig->frame,rig->twin?Vec{1.5,.225,.9}:Vec{1.3,.15,.2},{205,145,35,255});
#ifdef WRECKING_GPU_CRANE
  gpu->drawBelts();
#else
  for(auto& s:rig->shoes)box(*s.body,s.half,{65,78,92,255});
#endif
  for(int wi=0;wi<int(rig->wheels.size());wi++){auto& w=rig->wheels[wi];auto p=w->GetPos();auto ca=w->TransformPointLocalToParent({0,0,-.23}),cb=w->TransformPointLocalToParent({0,0,.23});
   Vector3 a{float(ca.x()),float(ca.y()),float(ca.z())},b{float(cb.x()),float(cb.y()),float(cb.z())};
   bool toothed=rig->twin&&!rig->reducedTracks&&wi%2==1;
   float radius=rig->wheelRadii[wi];
   DrawCylinderEx(a,b,radius,radius,32,{225,166,36,255});
   if(toothed){
    double angle;ChVector3d axis;w->GetRot().GetAngleAxis(angle,axis);
    rlPushMatrix();rlTranslatef(p.x(),p.y(),p.z());rlRotatef(angle*RAD2DEG,axis.x(),axis.y(),axis.z());
    double phase=CH_PI/2, toothRadius=TrackRig::gearRadius()-.065;
    for(int t=0;t<TrackRig::gearTeeth;t++){
     double a=phase+t*CH_2PI/TrackRig::gearTeeth;
     rlPushMatrix();rlTranslatef(toothRadius*cos(a),toothRadius*sin(a),0);rlRotatef(a*RAD2DEG,0,0,1);
     DrawCube({0,0,0},.16f,.035f,.46f,{185,130,30,255});rlPopMatrix();
    }rlPopMatrix();
   }
   auto marker=w->TransformPointLocalToParent({.55,0,.24});
   auto center=w->TransformPointLocalToParent({0,0,.24});
   DrawLine3D({float(center.x()),float(center.y()),float(center.z())},{float(marker.x()),float(marker.y()),float(marker.z())},BLACK);
  }
  if(crane){
   auto turnA=crane->frame->TransformPointLocalToParent({-.3,.225,0});
   auto turnB=crane->cab->TransformPointLocalToParent({0,-.6,0});
   DrawCylinderEx({float(turnA.x()),float(turnA.y()),float(turnA.z())},{float(turnB.x()),float(turnB.y()),float(turnB.z())},
    .62f,.62f,24,{70,80,85,255});
   box(*crane->cab,{1.1,.6,.75},{230,172,35,255});
   box(*crane->boom,{2.5,.175,.175},{245,187,40,255});
   // Windows are attached visual panels within the lumped cab mass.
   auto q=crane->cab->GetRot();double angle;ChVector3d axis;q.GetAngleAxis(angle,axis);
   auto p=crane->cab->GetPos();
   rlPushMatrix();rlTranslatef(p.x(),p.y(),p.z());rlRotatef(angle*RAD2DEG,axis.x(),axis.y(),axis.z());
   DrawCube({.3f,.2f,-.756f},1.15f,.55f,.02f,{49,126,167,255});
   DrawCube({.3f,.2f,.756f},1.15f,.55f,.02f,{49,126,167,255});
   DrawCube({1.106f,.2f,0},.02f,.55f,1.1f,{49,126,167,255});
   rlPopMatrix();
   for(auto& b:crane->blocks)box(*b.body,b.half,{163,190,198,255});
   auto ball=crane->ball.position,tip=crane->tip();
   Vector3 bp{float(ball.x),float(ball.y),float(ball.z)},tp{float(tip.x),float(tip.y),float(tip.z)};
   DrawSphereEx(bp,MountedCrane::ballRadius,20,24,{64,78,92,255});
   if(ballWire)DrawSphereWires(bp,MountedCrane::ballRadius+.002f,20,24,{103,124,145,255});
   DrawLine3D(tp,bp,{230,235,240,255});
  }
  EndMode3D();rlImGuiEnd();
  bool finish=smoke&&!verify&&++frames==(fpsBench?120:(rig->twin?60:120));
#ifdef WRECKING_GPU_CRANE
  if(verify&&rig->time>=8-1e-8){
   double raise=crane->boomAngle()-raiseStart;
   printf("gpu_crane_sim_s=%.3f forward_m=%.6f turn_rad=%.6f boom_raise_rad=%.6f cable_m=%.6f cable_error_m=%.6f mount_error_m=%.6f gpu_link_error_m=%.6f impact_Ns=%.6f\n",rig->time,straightDx,turnDelta,raise,crane->length,crane->peakCableError,crane->peakMountError,maxGpuError,crane->peakContactImpulse);
   result=!(std::isfinite(crane->ball.position.norm())&&std::isfinite(rig->frame->GetPos().Length())&&straightDx>.1&&std::abs(turnDelta)>.1&&raise>.02&&crane->length<3.25&&crane->peakCableError<.04&&crane->peakMountError<.03&&maxGpuError<.04&&crane->peakContactImpulse>1&&gpu->checkSupportReaction());
   finish=true;
  }
#endif
  if(finish){rlDrawRenderBatchActive();TakeScreenshot(
#ifdef WRECKING_GPU_CRANE
   "gpu_crane.png"
#else
   crane?"mounted_crane.png":(bench?"track_rig.png":(rig->twin?"chassis.png":"track_drive.png"))
#endif
   );}
  EndDrawing();
  if(finish)break;
 }
#ifndef WRECKING_GPU_CRANE
 if(smoke){
  double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-renderStart).count();
  printf("fps_smoke_frames=%d wall_s=%.3f average_fps=%.2f simulated_s=%.3f skipped_s=%.6f\n",frames,seconds,frames/seconds,rig->time-renderSimStart,dropped);
 }
#endif
 rlImGuiShutdown();rig.reset();CloseWindow();
#ifdef WRECKING_GPU_CRANE
 return result;
#else
 return 0;
#endif
}

int main(int argc,char** argv){
 try{return run(argc,argv);}
 catch(const std::exception& error){
  fprintf(stderr,"Simulation failed: %s\n",error.what());
  if(IsWindowReady())CloseWindow();return 1;
 }
}
