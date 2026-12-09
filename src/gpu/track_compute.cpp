// Independent GPU experiment: point-mass belt, not Chrono rigid tread physics.
#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include "raylib.h"
#include "rlgl.h"
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>
static constexpr int N=128, TOTAL=2*N;
struct Chassis { float pose[4],velocity[4]; };
struct Node { float p[4],old[4]; };
#include "track_shader.h"
using gpu_belt::source;

int main(int argc,char** argv){
 bool smoke=false,twin=false,driveTest=false;
 for(int i=1;i<argc;i++){
  if(!strcmp(argv[i],"--smoke"))smoke=true;
  if(!strcmp(argv[i],"--twin"))twin=true;
  if(!strcmp(argv[i],"--drive-test")){twin=true;smoke=true;driveTest=true;}
 }
 InitWindow(1100,700,"GPU track experiment | point-mass belt");
 if(!IsWindowReady())return 2;
 if(rlGetVersion()!=RL_OPENGL_43){fprintf(stderr,"Requires raylib built for OpenGL 4.3.\n");CloseWindow();return 2;}
 unsigned shader=rlCompileShader(source,RL_COMPUTE_SHADER);
 unsigned program=rlLoadComputeShaderProgram(shader);
 glDeleteShader(shader);
 if(!program){CloseWindow();return 2;}
 const float radius=.83f,pi=3.14159265358979323846f;
 const float perimeter=6.4f+2*pi*radius,rest=perimeter/N;
 std::array<Node,TOTAL> nodes{};
 Chassis body{};
 auto reset=[&](){
  for(int i=0;i<N;i++){
   float s=perimeter*i/N,x,y;
   if(s<3.2f){x=-1.6f+s;y=1+radius;}
   else if((s-=3.2f)<pi*radius){float t=pi/2-s/radius;x=1.6f+radius*cos(t);y=1+radius*sin(t);}
   else if((s-=pi*radius)<3.2f){x=1.6f-s;y=1-radius;}
   else {s-=3.2f;float t=-pi/2-s/radius;x=-1.6f+radius*cos(t);y=1+radius*sin(t);}
   nodes[i]={{x,y,0,0},{x,y,0,0}};nodes[i+N]=nodes[i];
  }
 };
 reset();
 unsigned in=rlLoadShaderBuffer(sizeof(nodes),nodes.data(),RL_DYNAMIC_COPY);
 unsigned out=rlLoadShaderBuffer(sizeof(nodes),nodes.data(),RL_DYNAMIC_COPY);
 unsigned chassisBuffer=rlLoadShaderBuffer(sizeof(body),&body,RL_DYNAMIC_COPY);
 rlBindShaderBuffer(chassisBuffer,2);
 int phaseLoc=glGetUniformLocation(program,"phase"),driveLoc=glGetUniformLocation(program,"drive");
 glUseProgram(program);glUniform1f(glGetUniformLocation(program,"rest"),rest);glUniform1i(glGetUniformLocation(program,"twin"),twin);glUseProgram(0);
 Camera3D camera{{0,2.2f,7},{0,.9f,0},{0,1,0},40,CAMERA_PERSPECTIVE};
 bool paused=!smoke;double accumulator=0,simTime=0,dropped=0;int frames=0;
 int testSteps=0,testResult=0;float straightX=0,straightZ=0,straightYaw=0,maxTestError=0;
 auto world=[&](float x,float y,float z){
  float c=cos(body.pose[2]),s=sin(body.pose[2]);
  return Vector3{body.pose[0]+c*x-s*z,y,body.pose[1]+s*x+c*z};
 };
 SetTargetFPS(60);
 while(!WindowShouldClose()){
  if(IsKeyPressed(KEY_SPACE))paused=!paused;
  if(IsKeyPressed(KEY_R)){reset();rlUpdateShaderBuffer(in,nodes.data(),sizeof(nodes),0);rlUpdateShaderBuffer(out,nodes.data(),sizeof(nodes),0);accumulator=0;simTime=0;dropped=0;body={};rlUpdateShaderBuffer(chassisBuffer,&body,sizeof(body),0);}
  double dt=GetFrameTime();if(!paused)accumulator+=driveTest?10.0/600:dt;
  float left=(IsKeyDown(KEY_W)?-1.0f:0)+(IsKeyDown(KEY_S)?1.0f:0);
  float right=twin?((IsKeyDown(KEY_I)?-1.0f:0)+(IsKeyDown(KEY_K)?1.0f:0)):left;
  if(smoke)left=right=-1;
  glUseProgram(program);
  int steps=0;
  while(accumulator>=1.0/600&&steps<20&&(!driveTest||testSteps<3000)){
   if(driveTest){left=testSteps<600?0:-1;right=testSteps<600?0:(testSteps<1800?-1:1);}
   glUniform2f(driveLoc,left,right);
   rlBindShaderBuffer(in,0);rlBindShaderBuffer(out,1);
   if(twin){glUniform1i(phaseLoc,2);rlComputeShaderDispatch(1,1,1);glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);}
   for(int pass=0;pass<25;pass++){
    rlBindShaderBuffer(in,0);rlBindShaderBuffer(out,1);glUniform1i(phaseLoc,pass==0?0:1);
    rlComputeShaderDispatch(twin?4:2,1,1);glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);std::swap(in,out);
   }
   accumulator-=1.0/600;simTime+=1.0/600;steps++;testSteps++;
   if(driveTest&&testSteps==1800){glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);rlReadShaderBuffer(chassisBuffer,&body,sizeof(body),0);straightX=body.pose[0];straightZ=body.pose[1];straightYaw=body.pose[2];}
  }
  if(accumulator>1.0/600){double keep=fmod(accumulator,1.0/600);dropped+=accumulator-keep;accumulator=keep;}
  glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);glUseProgram(0);
  // Readback is deliberately simple for this first experiment; it synchronizes.
  rlReadShaderBuffer(in,nodes.data(),sizeof(nodes),0);
  rlReadShaderBuffer(chassisBuffer,&body,sizeof(body),0);
  for(auto& n:nodes)if(!std::isfinite(n.p[0])||!std::isfinite(n.p[1])){fprintf(stderr,"Nonfinite GPU state\n");return 1;}
  if(!std::isfinite(body.pose[0])||!std::isfinite(body.pose[1])||!std::isfinite(body.pose[2])){fprintf(stderr,"Nonfinite chassis state\n");return 1;}
  if(twin){camera.position={body.pose[0]+6,4,body.pose[1]+7};camera.target={body.pose[0],.9f,body.pose[1]};}
  BeginDrawing();ClearBackground({22,29,39,255});BeginMode3D(camera);
  DrawPlane({body.pose[0],twin?.17f:0,body.pose[1]},{40,40},{45,55,65,255});DrawGrid(40,1);
  if(twin){rlPushMatrix();rlTranslatef(body.pose[0],1.1f,body.pose[1]);rlRotatef(-body.pose[2]*RAD2DEG,0,1,0);DrawCube({0,0,0},3.2f,.45f,1.5f,{49,126,167,255});rlPopMatrix();}
  for(int side=0;side<(twin?2:1);side++)for(float x:{-1.6f,1.6f}){
   float z=twin?(side==0?-1.1f:1.1f):0;
   DrawCylinderEx(world(x,1,z-.15f),world(x,1,z+.15f),.76f,.76f,32,ORANGE);
  }
  float maxError=0;
  for(int i=0;i<(twin?TOTAL:N);i++){
   auto& a=nodes[i];auto& b=nodes[(i/N)*N+(i+1)%N];
   float z=twin?(i<N?-1.1f:1.1f):0;
   DrawLine3D(world(a.p[0],a.p[1],z),world(b.p[0],b.p[1],z),SKYBLUE);
   DrawSphere(world(a.p[0],a.p[1],z),.03f,LIGHTGRAY);
   maxError=fmax(maxError,fabs(hypot(a.p[0]-b.p[0],a.p[1]-b.p[1])-rest));
  }
  EndMode3D();DrawText("GPU BELT EXPERIMENT | Space: pause | W/S: left | I/K: right | R: reset",20,20,20,RAYWHITE);
  DrawText(TextFormat("%s | FPS %d | sim %.2fs | skipped %.2fs | max link error %.4fm",paused?"Paused":"Running",GetFPS(),simTime,dropped,maxError),20,50,18,RAYWHITE);
  DrawText(twin?"TWO TRACK DRIVE | GPU planar chassis + simplified friction | constrained height/roll/pitch":"SINGLE BELT | fixed wheels | simplified contact",20,78,18,GRAY);
  if(twin)DrawText(TextFormat("Distance X/Z %.2f / %.2f m | heading %.1f deg | speed %.2f m/s",body.pose[0],body.pose[1],body.pose[2]*RAD2DEG,body.velocity[0]),20,104,18,RAYWHITE);
  maxTestError=fmax(maxTestError,maxError);
  EndDrawing();
  if(driveTest&&testSteps>=3000){
   printf("straight_x=%.6f straight_z=%.6f straight_yaw=%.6f turn_delta=%.6f max_link_error=%.6f\n",straightX,straightZ,straightYaw,body.pose[2]-straightYaw,maxTestError);
   testResult=!(straightX>.1f&&fabs(straightZ)<.15f&&fabs(straightYaw)<.1f&&fabs(body.pose[2]-straightYaw)>.1f&&maxTestError<.03f);
   break;
  }
  if(smoke&&!driveTest&&++frames>=120){printf("gpu_sim_s=%.3f max_link_error_m=%.6f\n",simTime,maxError);break;}
 }
 if(driveTest&&testSteps<3000)testResult=1;
 rlUnloadShaderBuffer(chassisBuffer);rlUnloadShaderBuffer(in);rlUnloadShaderBuffer(out);rlUnloadShaderProgram(program);CloseWindow();return testResult;
}
