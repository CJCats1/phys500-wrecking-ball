#include "scene/lab.h"
#include "coupling/coupling.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include "imgui.h"
#include "rlImGui.h"
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <vector>
using namespace chrono;
using physics::Vec;
Vector3 rv(Vec a){return{float(a.x),float(a.y),float(a.z)};}
void cube(ChBody& b,Vec half,Color color){
 double angle;ChVector3d axis;b.GetRot().GetAngleAxis(angle,axis);
 auto p=b.GetPos();
 rlPushMatrix();rlTranslatef(p.x(),p.y(),p.z());
 rlRotatef(float(angle*RAD2DEG),axis.x(),axis.y(),axis.z());
 DrawCube({0,0,0},half.x*2,half.y*2,half.z*2,color);
 DrawCubeWires({0,0,0},half.x*2,half.y*2,half.z*2,Fade(BLACK,.28f));
 rlPopMatrix();
}
int main(int argc,char** argv){
 int frames=0;bool headless=false;
 for(int i=1;i<argc;i++){std::string a=argv[i];if(a=="--smoke")frames=120;if(a=="--headless")headless=true;}
 auto lab=std::make_unique<Lab>();
 if(headless){
  auto start=std::chrono::steady_clock::now();
  for(int i=0;i<6000;i++)lab->tick(1.0/600);
  auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
  printf("duration=%.3f dt=%.9f cable_error_max_m=%.9g peak_contact_impulse_Ns=%.9g elapsed_ms=%.3f\n",lab->time,1.0/600,lab->peakError,lab->peakImpulse,ms);
  return std::isfinite(lab->ball.position.norm())&&lab->peakError<.05?0:1;
 }
 SetConfigFlags(FLAG_MSAA_4X_HINT|FLAG_WINDOW_RESIZABLE);
 InitWindow(1440,900,"PHYS 500 | Wrecking Ball - Coupling Lab");
 if(!IsWindowReady())return 2;
 SetTargetFPS(60);rlImGuiSetup(true);
 ImGui::GetStyle().WindowRounding=8;
 Camera3D cam{{13,10,15},{-1,2,0},{0,1,0},45,CAMERA_PERSPECTIVE};
 bool paused=frames==0;double accumulator=0,dropped=0;int count=0;
 float yaw=-.75f,pitch=.44f,zoom=22;Vector3 target={-1,2,0};
 while(!WindowShouldClose()){
  double frame=std::min(double(GetFrameTime()),.25);
  BeginDrawing();ClearBackground({19,26,36,255});rlImGuiBegin();
  ImGui::SetNextWindowPos({20,20},ImGuiCond_FirstUseEver);
  ImGui::SetNextWindowSize({355,0},ImGuiCond_FirstUseEver);
  ImGui::Begin("PHYS 500 / COUPLING LAB");
  ImGui::TextWrapped("Development rig: dynamic hinged boom, custom ball, rigid wall.");
  ImGui::TextWrapped("Detailed tracks, massive rope and elastic cubes are pending.");
  if(ImGui::Button(paused?"Run":"Pause"))paused=!paused;
  ImGui::SameLine();bool step=ImGui::Button("Step")&&paused;
  ImGui::SameLine();if(ImGui::Button("Reset")){lab=std::make_unique<Lab>();accumulator=0;paused=true;}
  ImGui::Separator();
  ImGui::Text("Simulation: %.3f s",lab->time);
  ImGui::Text("Ball: %.0f kg | Wall: 24 bodies",lab->ball.mass);
  ImGui::Text("Boom motor limit: 135 kNm");
  ImGui::Text("Cable length: %.3f m",lab->length);
  ImGui::Text("Cable error peak: %.5f m",lab->peakError);
  ImGui::Text("Cable impulse / dt: %.0f N",lab->tension);
  ImGui::Text("Peak collision impulse: %.1f Ns",lab->peakImpulse);
  ImGui::Text("Dropped time: %.4f s",dropped);
  ImGui::Text("Physics: 120 Hz / 5 substeps");
  ImGui::Separator();
  ImGui::TextWrapped("Space: pause   N: step   R: reset\nQ/E: pay out / reel in\nU/O: boom torque assist\nRight drag: orbit   Wheel: zoom\nMiddle drag: pan   Home: reset view");
  ImGui::TextWrapped("Fixed test stand. Ideal massless cable. Project-owned frictionless ball impulses; Chrono wall contacts and boom hinge.");
  ImGui::End();
  auto& io=ImGui::GetIO();
  if(!frames&&!io.WantCaptureKeyboard&&IsWindowFocused()){
   if(IsKeyPressed(KEY_SPACE))paused=!paused;
   if(IsKeyPressed(KEY_N)&&paused)step=true;
   if(IsKeyPressed(KEY_R)){lab=std::make_unique<Lab>();accumulator=0;paused=true;}
   lab->lengthRate=(IsKeyDown(KEY_Q)-IsKeyDown(KEY_E))*.5;
   lab->motor=(IsKeyDown(KEY_O)-IsKeyDown(KEY_U))*40000;
  }else{lab->lengthRate=0;lab->motor=0;}
  if(!io.WantCaptureMouse){
   Vector2 d=GetMouseDelta();
   if(IsMouseButtonDown(MOUSE_BUTTON_RIGHT)){yaw-=d.x*.005f;pitch=Clamp(pitch+d.y*.005f,.1f,1.4f);}
   if(IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)){target.x-=d.x*.015f;target.y+=d.y*.015f;}
   zoom=Clamp(zoom-GetMouseWheelMove(),6,45);
  }
  if(!io.WantCaptureKeyboard&&IsKeyPressed(KEY_HOME)){yaw=-.75f;pitch=.44f;zoom=22;target={-1,2,0};}
  cam.target=target;cam.position={target.x+zoom*cosf(pitch)*sinf(yaw),target.y+zoom*sinf(pitch),target.z+zoom*cosf(pitch)*cosf(yaw)};
  constexpr double tick=1.0/120;
  if(!paused)accumulator+=frame;else accumulator=0;
  if(step)accumulator=tick;
  int ticks=0;
  while(accumulator>=tick&&ticks<12){for(int s=0;s<5;s++)lab->tick(tick/5);accumulator-=tick;ticks++;}
  if(accumulator>=tick){dropped+=accumulator;accumulator=0;}
  BeginMode3D(cam);
  DrawPlane({0,-.005f,0},{40,30},{39,49,58,255});DrawGrid(40,1);
  DrawCube({-5.063f,1.194f,0},1.4f,2.388f,1.4f,{220,160,33,255});
  cube(*lab->boom,{2.5,.175,.175},{245,185,40,255});
  for(auto& b:lab->blocks)cube(*b.body,b.half,{163,190,198,255});
  auto p=rv(lab->ball.position);
  DrawSphere(p,.65f,{53,64,78,255});DrawSphereWires(p,.655f,12,16,{126,145,164,255});
  DrawLine3D(rv(lab->tip()),p,{226,232,236,255});
  EndMode3D();
  DrawText("WRECKING BALL",405,28,28,{235,239,243,255});
  DrawText(paused?"PAUSED / press Space to run":"COUPLING DEVELOPMENT RIG",407,65,16,{240,188,75,255});
  rlImGuiEnd();EndDrawing();
  if(frames&&++count>=frames){TakeScreenshot("coupling_lab.png");break;}
 }
 rlImGuiShutdown();CloseWindow();
}
