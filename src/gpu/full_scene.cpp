#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include "imgui.h"
#include "rlImGui.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
struct V4 {float x=0,y=0,z=0,w=0;};
struct Rigid {V4 p,q,v,omega,size,invI,oldp,oldq;};
struct Node {V4 p,old;};
struct PanelJoint {V4 local,relative,info;};
struct State {V4 targets,force,torque,metrics,diagnostics;};
static_assert(sizeof(Rigid)==128&&sizeof(Node)==32&&sizeof(State)==80);
#include "elastic.h"
#include "demo.h"
struct Scene {
 std::unique_ptr<SoftField> soft;
 int targetPreset=0;std::array<Vector3,24> targetStarts{};
 int softCubes=12;bool softAnchored=false,softCheck=false;
 std::array<PanelJoint,24> panelJoints{};unsigned panelBuffer=0;
 std::array<Rigid,29> bodies{};std::array<Node,256> nodes{};State state{};
 bool doublePendulum=false;
 unsigned program=0,bodyBuffer=0,correctionBuffer=0,beltIn=0,beltOut=0,stateBuffer=0;
 int phaseLoc,driveLoc,actuateLoc,hLoc;static constexpr double h=1.0/240;
 Scene(bool restCheck=false,bool frictionCheck=false,bool useDouble=false,bool elasticCheck=false):doublePendulum(useDouble),softCheck(elasticCheck){
  if(softCheck)softCubes=3;
  std::ifstream file(GPU_FULL_SHADER_PATH);std::stringstream stream;stream<<file.rdbuf();
  if(!file)throw std::runtime_error("Cannot read full GPU shader");
  unsigned shader=rlCompileShader(stream.str().c_str(),RL_COMPUTE_SHADER);
  program=rlLoadComputeShaderProgram(shader);glDeleteShader(shader);
  if(!program)throw std::runtime_error("Full GPU shader failed to compile");
  hLoc=glGetUniformLocation(program,"h");phaseLoc=glGetUniformLocation(program,"phase");driveLoc=glGetUniformLocation(program,"drive");actuateLoc=glGetUniformLocation(program,"actuate");
  reset(restCheck,frictionCheck);
 }
 ~Scene(){for(unsigned buffer:{bodyBuffer,correctionBuffer,beltIn,beltOut,stateBuffer,panelBuffer})if(buffer)rlUnloadShaderBuffer(buffer);if(program)rlUnloadShaderProgram(program);}
 void reset(bool restCheck=false,bool frictionCheck=false){
  bodies={};nodes={};state={};state.targets={.75f,0,3.5f,0};
  auto add=[&](int i,Vector3 p,Vector3 size,float mass,Quaternion q){
   auto& b=bodies[i];b.p={p.x,p.y,p.z,1/mass};b.q={q.x,q.y,q.z,q.w};b.size={size.x,size.y,size.z,0};
   b.invI={3/(mass*(size.y*size.y+size.z*size.z)),3/(mass*(size.x*size.x+size.z*size.z)),3/(mass*(size.x*size.x+size.y*size.y)),0};b.oldp=b.p;b.oldq=b.q;
  };
  add(0,{0,.98f,0},{2.4f,.96f,1.63f},3412,QuaternionIdentity());
  add(1,{-.3f,2.3f,0},{1.1f,.6f,.75f},2200,QuaternionIdentity());
  auto q=QuaternionFromAxisAngle({0,0,1},.75f);auto root=Vector3{.5f,2.55f,0};auto center=Vector3Add(root,Vector3RotateByQuaternion({2.5f,0,0},q));
  add(2,center,{2.5f,.175f,.175f},800,q);
  auto tip=Vector3Add(root,Vector3RotateByQuaternion({5,0,0},q));
  add(3,Vector3Add(tip,{-1.6f,-sqrtf(3.5f*3.5f-1.6f*1.6f),0}),{.65f,.65f,.65f},500,QuaternionIdentity());
  if(restCheck){bodies[3].p.x=tip.x;bodies[3].p.y=tip.y-3.5f;bodies[3].oldp=bodies[3].p;}
  for(int i=1;i<4;i++){bodies[i].p.y+=.08f;bodies[i].oldp=bodies[i].p;}
  bodies[3].invI={1/(.4f*500*.65f*.65f),1/(.4f*500*.65f*.65f),1/(.4f*500*.65f*.65f),0};
  if(doublePendulum){
   float upper=3.5f*.55f,lower=3.5f*.45f;
   Vector3 raisedTip=Vector3Add(tip,{0,.08f,0});
   Vector3 upperPosition=Vector3Add(raisedTip,restCheck?Vector3{0,-upper,0}:Vector3{-.65f,-sqrtf(upper*upper-.65f*.65f),0});
   Vector3 lowerPosition=Vector3Add(upperPosition,restCheck?Vector3{0,-lower,0}:Vector3{-.8f,-sqrtf(lower*lower-.8f*.8f-.25f*.25f),.25f});
   add(3,upperPosition,{.35f,.35f,.35f},150,QuaternionIdentity());
   add(28,lowerPosition,{.65f,.65f,.65f},350,QuaternionIdentity());
   bodies[3].invI={1/(.4f*150*.35f*.35f),1/(.4f*150*.35f*.35f),1/(.4f*150*.35f*.35f),0};
   bodies[28].invI={1/(.4f*350*.65f*.65f),1/(.4f*350*.65f*.65f),1/(.4f*350*.65f*.65f),0};
  }
  for(int y=0;y<4;y++)for(int z=0;z<6;z++)add(4+y*6+z,{5.8f,.365f+y*.735f,(z-2.5f)*.735f},{.36f,.36f,.36f},186.624f,QuaternionIdentity());
  if(targetPreset==1){
   int next=4;
   auto piece=[&](Vector3 p,Vector3 half,float mass,Quaternion q=QuaternionIdentity()){add(next++,p,half,mass,q);};
   // Separate rigid panels, held together by breakable numerical connections.
   for(int side=0;side<2;side++)for(int row=0;row<2;row++)for(int col=0;col<3;col++){
    if(side==0&&row==0&&col==2)continue; // Door opening on the right.
    piece({side?9.4f:5.8f,.58f+1.16f*row,(col-1)*1.16f},{.16f,.575f,.575f},90);
   }
   for(float z:{-1.75f,1.75f})for(int col=0;col<2;col++)piece({6.79f+1.62f*col,1.16f,z},{.805f,1.155f,.16f},140);
   for(float x:{6.7f,8.5f})for(float side:{-1.f,1.f})piece({x,2.93f,side*1.1f},{.895f,.10f,1.15f},65,QuaternionFromAxisAngle({1,0,0},side*.45f));
   for(int row=0;row<2;row++)piece({8.5f,3.42f+row*.61f,1.05f},{.20f,.30f,.20f},30);
   for(float x:{6.1f,9.1f})piece({x,1.55f,0},{.10f,1.545f,.10f},70);
   piece({7.6f,3.20f,0},{1.60f,.10f,.13f},65); // Ridge rests on the two interior posts.
   if(next!=28)throw std::runtime_error("House target layout must contain 24 pieces");
  }
  if(targetPreset>=2)for(int i=4;i<28;i++){
   int k=i-4;add(i,{9.8f+(k%3)*.75f,.365f+(k/6)*.735f,(k%6<3?-4.f:4.f)},{.36f,.36f,.36f},100,QuaternionIdentity());
  }
  for(int i=4;i<28;i++)targetStarts[i-4]={bodies[i].p.x,bodies[i].p.y,bodies[i].p.z};
  if(frictionCheck)for(int i=22;i<28;i++)bodies[i].v.x=.25f;
  if(softCheck){
   state.targets.x=.45f;auto boomQ=QuaternionFromAxisAngle({0,0,1},.45f);auto base=Vector3Add(root,{0,.08f,0});auto boomPosition=Vector3Add(base,Vector3RotateByQuaternion({2.5f,0,0},boomQ));
   bodies[2].p.x=boomPosition.x;bodies[2].p.y=boomPosition.y;bodies[2].p.z=boomPosition.z;bodies[2].q={boomQ.x,boomQ.y,boomQ.z,boomQ.w};bodies[2].oldp=bodies[2].p;bodies[2].oldq=bodies[2].q;
   auto end=Vector3Add(base,Vector3RotateByQuaternion({5,0,0},boomQ));bodies[3].p.x=end.x-1.6f;bodies[3].p.y=end.y-sqrtf(3.5f*3.5f-1.6f*1.6f);bodies[3].oldp=bodies[3].p;
   if(doublePendulum){float upper=3.5f*.55f,lower=3.5f*.45f;bodies[3].p.x=end.x-.65f;bodies[3].p.y=end.y-sqrtf(upper*upper-.65f*.65f);bodies[3].p.z=0;bodies[3].oldp=bodies[3].p;bodies[28].p.x=bodies[3].p.x-.8f;bodies[28].p.y=bodies[3].p.y-sqrtf(lower*lower-.8f*.8f-.25f*.25f);bodies[28].p.z=.25f;bodies[28].oldp=bodies[28].p;}
  }
  float perimeter=6.4f+2*PI*.83f;
  for(int i=0;i<128;i++){
   float s=perimeter*i/128,x,y;
   if(s<3.2f){x=-1.6f+s;y=.83f;}
   else if((s-=3.2f)<PI*.83f){float a=PI/2-s/.83f;x=1.6f+.83f*cosf(a);y=.83f*sinf(a);}
   else if((s-=PI*.83f)<3.2f){x=1.6f-s;y=-.83f;}
   else{s-=3.2f;float a=-PI/2-s/.83f;x=-1.6f+.83f*cosf(a);y=.83f*sinf(a);}
   nodes[i]={{x,y,0,0},{x,y,0,0}};nodes[i+128]=nodes[i];
  }
  panelJoints={};
  if(targetPreset==1)for(int i=5;i<28;i++){
   int parent=4;float best=1e20;
   for(int j=4;j<i;j++){
    Vector3 d{bodies[i].p.x-bodies[j].p.x,bodies[i].p.y-bodies[j].p.y,bodies[i].p.z-bodies[j].p.z};
    float score=Vector3Length(d);if(score<best){best=score;parent=j;}
   }
   auto& child=bodies[i];auto& base=bodies[parent];Quaternion parentQ{base.q.x,base.q.y,base.q.z,base.q.w};
   auto local=Vector3RotateByQuaternion({child.p.x-base.p.x,child.p.y-base.p.y,child.p.z-base.p.z},QuaternionInvert(parentQ));
   auto relative=QuaternionMultiply(QuaternionInvert(parentQ),{child.q.x,child.q.y,child.q.z,child.q.w});
   panelJoints[i-4]={{local.x,local.y,local.z,0},{relative.x,relative.y,relative.z,relative.w},{float(parent),1,0,0}};
  }
  if(!panelBuffer)panelBuffer=rlLoadShaderBuffer(sizeof(panelJoints),panelJoints.data(),RL_DYNAMIC_COPY);else rlUpdateShaderBuffer(panelBuffer,panelJoints.data(),sizeof(panelJoints),0);
  if(!bodyBuffer){
   bodyBuffer=rlLoadShaderBuffer(sizeof(bodies),bodies.data(),RL_DYNAMIC_COPY);
   correctionBuffer=rlLoadShaderBuffer(29*2*sizeof(V4),nullptr,RL_DYNAMIC_COPY);
   beltIn=rlLoadShaderBuffer(sizeof(nodes),nodes.data(),RL_DYNAMIC_COPY);beltOut=rlLoadShaderBuffer(sizeof(nodes),nodes.data(),RL_DYNAMIC_COPY);
   stateBuffer=rlLoadShaderBuffer(sizeof(state),&state,RL_DYNAMIC_COPY);
  }else{
   rlUpdateShaderBuffer(bodyBuffer,bodies.data(),sizeof(bodies),0);rlUpdateShaderBuffer(beltIn,nodes.data(),sizeof(nodes),0);rlUpdateShaderBuffer(beltOut,nodes.data(),sizeof(nodes),0);rlUpdateShaderBuffer(stateBuffer,&state,sizeof(state),0);
  }
  std::array<V4,58> clearCorrections{};rlUpdateShaderBuffer(correctionBuffer,clearCorrections.data(),sizeof(clearCorrections),0);
  if(!soft)soft=std::make_unique<SoftField>();soft->count=softCubes;soft->anchored=softAnchored;soft->check=softCheck;soft->layout=targetPreset;soft->reset();
 }
 void bindRigid(){glUseProgram(program);rlBindShaderBuffer(bodyBuffer,0);rlBindShaderBuffer(correctionBuffer,1);rlBindShaderBuffer(beltIn,2);rlBindShaderBuffer(beltOut,3);rlBindShaderBuffer(stateBuffer,4);rlBindShaderBuffer(panelBuffer,8);}
 void dispatch(int phase,int groups=1){glUniform1i(phaseLoc,phase);rlComputeShaderDispatch(groups,1,1);glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);}
 void tick(float left,float right,Vector3 controls){
  glUseProgram(program);glUniform1i(glGetUniformLocation(program,"doublePendulum"),doublePendulum);glUniform1i(glGetUniformLocation(program,"houseMode"),targetPreset==1);glUniform1f(hLoc,h);glUniform2f(driveLoc,left,right);glUniform3f(actuateLoc,controls.x,controls.y,controls.z);
  rlBindShaderBuffer(bodyBuffer,0);rlBindShaderBuffer(correctionBuffer,1);rlBindShaderBuffer(beltIn,2);rlBindShaderBuffer(beltOut,3);rlBindShaderBuffer(stateBuffer,4);
  if(soft)soft->predict(bodyBuffer,doublePendulum);bindRigid();dispatch(5);dispatch(0);
  for(int k=0;k<24;k++){if(targetPreset==1)dispatch(14);dispatch(1);dispatch(2);dispatch(3);if(soft&&k%6==5){soft->collide(bodyBuffer,doublePendulum);bindRigid();}}
  dispatch(3);dispatch(4);if(soft)soft->finish(bodyBuffer,doublePendulum);bindRigid();
  for(int k=0;k<25;k++){
   rlBindShaderBuffer(beltIn,2);rlBindShaderBuffer(beltOut,3);dispatch(k==0?6:7,4);std::swap(beltIn,beltOut);
  }
  glUseProgram(0);
 }
 bool read(){
  glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);rlReadShaderBuffer(bodyBuffer,bodies.data(),sizeof(bodies),0);rlReadShaderBuffer(beltIn,nodes.data(),sizeof(nodes),0);rlReadShaderBuffer(stateBuffer,&state,sizeof(state),0);
  for(auto& b:bodies){std::array<float,32> values;std::memcpy(values.data(),&b,sizeof(b));for(float value:values)if(!std::isfinite(value))return false;}
  if(soft)soft->read();if(targetPreset==1)rlReadShaderBuffer(panelBuffer,panelJoints.data(),sizeof(panelJoints),0);
  for(auto& n:nodes)if(!std::isfinite(n.p.x)||!std::isfinite(n.p.y))return false;return true;
 }
};
Vector3 position(const Rigid& b){return{b.p.x,b.p.y,b.p.z};}
Quaternion rotation(const Rigid& b){return{b.q.x,b.q.y,b.q.z,b.q.w};}
Vector3 world(const Rigid& b,Vector3 local){return Vector3Add(position(b),Vector3RotateByQuaternion(local,rotation(b)));}
void transform(const Rigid& b){auto p=position(b);Vector3 axis;float a;QuaternionToAxisAngle(rotation(b),&axis,&a);rlTranslatef(p.x,p.y,p.z);rlRotatef(a*RAD2DEG,axis.x,axis.y,axis.z);}
void box(const Rigid& b,Vector3 half,Color color,Vector3 offset={0,0,0}){rlPushMatrix();transform(b);rlTranslatef(offset.x,offset.y,offset.z);DrawCube({0,0,0},half.x*2,half.y*2,half.z*2,color);DrawCubeWires({0,0,0},half.x*2,half.y*2,half.z*2,BLACK);rlPopMatrix();}
int run(int argc,char** argv){
 bool verify=false,smoke=false,restCheck=false,frictionCheck=false,useDouble=false,softCheck=false,springCheck=false,firmMaterial=false,demoRequested=false,demoCheck=false,recordDemo=false,recordScene=false,targetCheck=false;int requestedTargets=0;int testSteps=1920;for(int i=1;i<argc;i++){if(!strcmp(argv[i],"--record-scene")){recordScene=true;verify=true;}if(!strcmp(argv[i],"--house"))requestedTargets=1;if(!strcmp(argv[i],"--foam-wall"))requestedTargets=2;if(!strcmp(argv[i],"--soft-towers"))requestedTargets=3;if(!strcmp(argv[i],"--target-check")){targetCheck=true;verify=true;}if(!strcmp(argv[i],"--record-demo")){recordDemo=true;demoRequested=true;demoCheck=true;verify=true;testSteps=GuidedDemo::duration;}if(!strcmp(argv[i],"--demo"))demoRequested=true;if(!strcmp(argv[i],"--demo-check")){demoRequested=true;demoCheck=true;verify=true;testSteps=GuidedDemo::duration;}if(!strcmp(argv[i],"--firm"))firmMaterial=true;if(!strcmp(argv[i],"--soft-soak")){softCheck=true;verify=true;testSteps=4800;}if(!strcmp(argv[i],"--soft-spring-check"))springCheck=true;if(!strcmp(argv[i],"--soft-check")){softCheck=true;verify=true;}if(!strcmp(argv[i],"--double-pendulum"))useDouble=true;if(!strcmp(argv[i],"--verify"))verify=true;if(!strcmp(argv[i],"--friction-check")){frictionCheck=true;restCheck=true;verify=true;}if(!strcmp(argv[i],"--rest-check")){restCheck=true;verify=true;}if(!strcmp(argv[i],"--smoke"))smoke=true;}
 InitWindow(1280,800,"PHYS 500 | Full GPU Crane");if(!IsWindowReady()||rlGetVersion()!=RL_OPENGL_43)throw std::runtime_error("OpenGL 4.3 is required");
 SetTargetFPS(60);rlImGuiSetup(true);int result=0;
 {
  DemoRecorder recorder(recordDemo||recordScene,recordScene?"gpu_scene_clip.mp4":"gpu_classroom_demo.mp4");
  Scene scene(restCheck,frictionCheck,useDouble,softCheck);if(requestedTargets){scene.targetPreset=requestedTargets;scene.softCubes=requestedTargets==1?4:12;if(requestedTargets>=2){scene.soft->stiffness=4000;scene.soft->damping=18;}scene.reset(restCheck,frictionCheck);}if(firmMaterial){scene.soft->stiffness=4000;scene.soft->damping=18;}if(springCheck){bool passed=verifyElasticSprings(*scene.soft,scene.bodyBuffer);rlImGuiShutdown();return passed?0:1;}bool demoActive=demoRequested,showTrails=demoRequested,showConstraints=demoRequested,captureRequested=false;std::vector<Vector3> ballTrail;std::ofstream demoCsv;
  auto openDemoLog=[&](){demoCsv.open("gpu_demo_metrics.csv",std::ios::trunc);demoCsv<<"tick,time_s,x_m,z_m,mount_error_m,cable_error_m,strain,min_volume,ball_block_contacts\n";};if(demoRequested)openDemoLog();
  bool paused=!verify&&!smoke&&!demoRequested,pendingStep=false;float speed=1,yaw=-.8f,pitch=.4f,distance=17;Vector3 pan{};double accumulator=0,time=0,dropped=0;int frames=0,totalSteps=0;bool softWire=true;float maxSoftStrain=0,minSoftVolume=1;int maxInverted=0;
  Camera3D camera{{5,3,7},{0,2,0},{0,1,0},40,CAMERA_PERSPECTIVE};
  float driveStart=0,straight=0,turnStart=0,turn=0,maxCable=0,maxMount=0,maxBelt=0,maxBlockTravel=0,maxPenetration=0;bool began=false,turned=false,actuated=false;result=verify?1:0;
  auto heading=[&](){auto f=Vector3RotateByQuaternion({1,0,0},rotation(scene.bodies[0]));return atan2f(-f.z,f.x);};
  while(!WindowShouldClose()){
   float left=0,right=0;Vector3 controls{};
   if(!ImGui::GetCurrentContext()||!ImGui::GetIO().WantCaptureKeyboard){
    if(IsKeyPressed(KEY_SPACE))paused=!paused;
    if(IsKeyPressed(KEY_N)&&paused)pendingStep=true;
    if(IsKeyPressed(KEY_HOME)){pan={};yaw=-.8f;pitch=.4f;distance=17;}
    if(IsKeyPressed(KEY_R)){scene.reset(restCheck,frictionCheck);demoActive=false;ballTrail.clear();paused=true;time=accumulator=dropped=0;totalSteps=0;}
    if(IsWindowFocused()){left=IsKeyDown(KEY_S)-IsKeyDown(KEY_W);right=IsKeyDown(KEY_K)-IsKeyDown(KEY_I);controls={float(IsKeyDown(KEY_O)-IsKeyDown(KEY_U)),float(IsKeyDown(KEY_J)-IsKeyDown(KEY_L)),float(IsKeyDown(KEY_Q)-IsKeyDown(KEY_E))};}
   }
   if(!paused)accumulator+=verify?1.0/60:std::min(double(GetFrameTime()),.1)*speed;
   if(paused&&pendingStep){accumulator=1.0/60;pendingStep=false;}
   int steps=0;
   while(accumulator+1e-9>=Scene::h&&steps<32&&(!verify||totalSteps<testSteps)&&(!demoActive||totalSteps<GuidedDemo::duration)){
    if(verify&&!restCheck&&!softCheck&&!targetCheck){
     if(time>=3&&!began){driveStart=scene.bodies[0].p.x;began=true;}
     if(time>=5&&!turned){straight=scene.bodies[0].p.x-driveStart;turnStart=heading();turned=true;}
     if(time>=7&&!actuated){turn=heading()-turnStart;actuated=true;}
     left=time>=3&&time<7?-1:0;right=time>=3&&time<5?-1:(time>=5&&time<7?1:0);controls=time>=7?Vector3{1,1,-1}:Vector3{};
    }
    if(restCheck||softCheck||targetCheck){left=right=0;controls={};}
    if(demoActive)GuidedDemo::controls(totalSteps,left,right,controls);
    scene.tick(left,right,controls);time=++totalSteps*Scene::h;accumulator-=Scene::h;steps++;
   }
   if(accumulator>=Scene::h){double keep=fmod(accumulator,Scene::h);dropped+=accumulator-keep;accumulator=keep;}
   if(!scene.read())throw std::runtime_error("Nonfinite full-GPU state");
   if(steps&&demoActive&&demoCsv){demoCsv<<totalSteps<<","<<time<<","<<scene.bodies[0].p.x<<","<<scene.bodies[0].p.z<<","<<scene.state.metrics.x<<","<<scene.state.metrics.y<<","<<scene.soft->maxStrain<<","<<scene.soft->minVolumeRatio<<","<<scene.state.diagnostics.x<<"\n";}
   if(steps&&showTrails){ballTrail.push_back(position(scene.bodies[scene.doublePendulum?28:3]));if(ballTrail.size()>600)ballTrail.erase(ballTrail.begin());}
   if(demoActive&&totalSteps>=GuidedDemo::duration){demoActive=false;paused=true;if(demoCsv)demoCsv.close();}
   minSoftVolume=std::min(minSoftVolume,scene.soft->minVolumeRatio);maxInverted=std::max(maxInverted,scene.soft->invertedTetrahedra);
   maxSoftStrain=std::max(maxSoftStrain,scene.soft->maxStrain);
   maxMount=std::max(maxMount,scene.state.metrics.x);maxCable=std::max(maxCable,scene.state.metrics.y);
   float beltError=0;for(int i=0;i<256;i++){auto a=scene.nodes[i].p,b=scene.nodes[(i/128)*128+(i+1)%128].p;beltError=std::max(beltError,fabsf(hypotf(a.x-b.x,a.y-b.y)-(6.4f+2*PI*.83f)/128));}maxBelt=std::max(maxBelt,beltError);
   for(int i=0;i<(scene.doublePendulum?29:28);i++){
    auto& b=scene.bodies[i];float extent=b.size.x;
    if(i!=3&&i!=28){auto x=Vector3RotateByQuaternion({1,0,0},rotation(b)),y=Vector3RotateByQuaternion({0,1,0},rotation(b)),z=Vector3RotateByQuaternion({0,0,1},rotation(b));extent=fabsf(x.y)*b.size.x+fabsf(y.y)*b.size.y+fabsf(z.y)*b.size.z;}
    maxPenetration=std::max(maxPenetration,extent-b.p.y);
   }
   for(int i=4;i<28;i++)maxBlockTravel=std::max(maxBlockTravel,fabsf(scene.bodies[i].p.x-scene.targetStarts[i-4].x));
   BeginDrawing();ClearBackground({22,29,39,255});rlImGuiBegin();ImGui::SetNextWindowSize({390,0},ImGuiCond_Always);ImGui::Begin("Full GPU crane");
   if(ImGui::Button(paused?"Run":"Pause"))paused=!paused;ImGui::SameLine();if(ImGui::Button("Step")&&paused)pendingStep=true;ImGui::SameLine();if(ImGui::Button("Reset")){scene.reset(restCheck,frictionCheck);demoActive=false;ballTrail.clear();paused=true;time=accumulator=dropped=0;totalSteps=0;}
   ImGui::BeginDisabled(verify);
   if(ImGui::Button("Start guided demo")){scene.targetPreset=0;scene.softCheck=false;scene.softCubes=12;scene.softAnchored=false;scene.reset(false,false);time=accumulator=dropped=0;totalSteps=0;pendingStep=false;ballTrail.clear();began=turned=actuated=false;maxCable=maxMount=maxBelt=maxSoftStrain=maxPenetration=0;minSoftVolume=1;maxInverted=0;demoActive=true;paused=false;speed=1;if(demoCsv.is_open())demoCsv.close();openDemoLog();}
   ImGui::SameLine();if(ImGui::Button("Take control")){demoActive=false;if(demoCsv)demoCsv.close();}
   ImGui::EndDisabled();
   if(demoActive)ImGui::TextWrapped("%s",GuidedDemo::stage(totalSteps));
   ImGui::Checkbox("Ball trail",&showTrails);ImGui::SameLine();ImGui::Checkbox("Cable / joint overlay",&showConstraints);
   if(ImGui::Button("Save screenshot"))captureRequested=true;
   ImGui::Text("All simulation steps run on the GPU");ImGui::Text("%d rigid bodies | 256 belt nodes",scene.doublePendulum?29:28);
   if(ImGui::CollapsingHeader("Scene and elastic settings")){
   ImGui::BeginDisabled(!paused||verify||demoActive);int pendulumMode=scene.doublePendulum?1:0;
   if(ImGui::Combo("Pendulum",&pendulumMode,"Single ball\0Double pendulum\0")){
    scene.doublePendulum=pendulumMode==1;scene.reset(restCheck,frictionCheck);time=accumulator=dropped=0;totalSteps=0;pendingStep=false;
   }ImGui::EndDisabled();
   ImGui::BeginDisabled(!paused||verify||demoActive);
   int targets=scene.targetPreset;
   if(ImGui::Combo("Destroy targets",&targets,"Block wall + soft field\0Panel house + cushions\0Foam wall + block stacks\0Jelly towers + block stacks\0")){
    scene.targetPreset=targets;scene.softCheck=false;scene.softCubes=targets==1?4:12;if(targets>=2){scene.soft->stiffness=4000;scene.soft->damping=18;}scene.softAnchored=false;scene.reset(restCheck,frictionCheck);time=accumulator=dropped=0;totalSteps=0;pendingStep=false;ballTrail.clear();
   }
   ImGui::TextWrapped(scene.targetPreset==1?"Connected wall and roof panels, chimney and soft cushions. Break the connections to bring it down.":scene.targetPreset>=2?"Stacked deformable spring bodies plus extra masonry piles.":"Swing into the masonry wall, or drive over to the soft field.");
   int displaced=0;for(int i=4;i<28;i++)if(Vector3Distance(position(scene.bodies[i]),scene.targetStarts[i-4])>.3f)displaced++;
   ImGui::Text("Pieces moved: %d / 24",displaced);
   if(scene.targetPreset==1){int broken=0;for(int i=1;i<24;i++)if(scene.panelJoints[i].info.y==0)broken++;ImGui::Text("Panel connections broken: %d / 23",broken);ImGui::TextWrapped("Breakable connections: hard impacts or joint stretching.");}
   int cubes=scene.softCubes;bool anchored=scene.softAnchored;
   bool rebuild=ImGui::SliderInt("Elastic cubes",&cubes,0,12);rebuild|=ImGui::Checkbox("Anchor cube bottoms",&anchored);
   if(rebuild){scene.softCubes=cubes;scene.softAnchored=anchored;scene.reset(restCheck,frictionCheck);time=accumulator=dropped=0;totalSteps=0;pendingStep=false;}
   if(ImGui::Button("Elastic impact demo")){scene.targetPreset=0;scene.softCheck=true;scene.softCubes=3;scene.softAnchored=false;scene.reset(restCheck,frictionCheck);time=accumulator=dropped=0;totalSteps=0;pendingStep=false;}
   ImGui::SameLine();if(ImGui::Button("Full field")){scene.targetPreset=0;scene.softCheck=false;scene.softCubes=12;scene.softAnchored=false;scene.reset(restCheck,frictionCheck);time=accumulator=dropped=0;totalSteps=0;pendingStep=false;}
   ImGui::EndDisabled();
   ImGui::BeginDisabled(demoActive||verify);
   int material=scene.soft->stiffness>2500?1:0;
   if(ImGui::Combo("Spring material",&material,"Soft\0Firm\0")){scene.soft->stiffness=material?4000:2000;scene.soft->damping=material?18:10;}
   ImGui::EndDisabled();
   if(scene.targetPreset>=2)ImGui::TextWrapped("Stacked targets start with Firm material. Soft may fold under heavy stacks.");
   ImGui::Text("k %.0f N/m | damping %.0f Ns/m",scene.soft->stiffness,scene.soft->damping);
   ImGui::Text("Elastic strain %.1f%% | energy %.1f J",100*scene.soft->maxStrain,scene.soft->springEnergy);
   ImGui::Text("Min cell volume %.2fx | inverted %d",scene.soft->minVolumeRatio,scene.soft->invertedTetrahedra);
   ImGui::Checkbox("Elastic surface wireframe",&softWire);
   }
   if(!paused)ImGui::TextDisabled("Pause to change modes or cube count");
   if(scene.doublePendulum)ImGui::Text("Upper %.2f m | Lower %.2f m",scene.state.targets.z*.55f,scene.state.targets.z*.45f);ImGui::Text("FPS %d | sim %.2f s | skipped %.2f s",GetFPS(),time,dropped);ImGui::SliderFloat("Simulation speed",&speed,.1f,1);
   ImGui::Text("Mount %.4f m | Cable %.4f m",scene.state.metrics.x,scene.state.metrics.y);ImGui::Text("Belt error %.4f m",beltError);ImGui::Text("Boom %.1f deg | Cab %.1f deg",scene.state.targets.x*RAD2DEG,scene.state.targets.y*RAD2DEG);ImGui::Text("Cable length %.2f m",scene.state.targets.z);
   ImGui::TextWrapped("Space: run/pause. W/S: left track. I/K: right track. J/L: cab. U/O: boom. Q/E: cable. R: reset. N: single step. Home: reset camera.");ImGui::TextWrapped("Right drag: orbit. Middle drag: pan. Wheel: zoom.");ImGui::Separator();ImGui::TextWrapped("Experimental GPU position-based solver. Approximate motors, friction and contacts. Not equivalent to the Chrono model.");ImGui::End();
   if(!ImGui::GetIO().WantCaptureMouse){auto d=GetMouseDelta();if(IsMouseButtonDown(MOUSE_BUTTON_RIGHT)){yaw-=d.x*.005f;pitch=Clamp(pitch+d.y*.005f,.1f,1.3f);}if(IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)){pan.x-=d.x*.015f*cosf(yaw);pan.z+=d.x*.015f*sinf(yaw);pan.y+=d.y*.015f;}distance=Clamp(distance-GetMouseWheelMove(),4,35);}
   auto focus=Vector3Add(position(scene.bodies[0]),Vector3Add({-.2f,1.5f,-1.7f},pan));camera.target=focus;camera.position={focus.x+distance*cosf(pitch)*sinf(yaw),focus.y+distance*sinf(pitch),focus.z+distance*cosf(pitch)*cosf(yaw)};
   BeginMode3D(camera);DrawPlane({0,-.03f,0},{100,60},{39,49,58,255});DrawGrid(60,1);
   box(scene.bodies[0],{1.5f,.225f,.9f},{205,145,35,255},{0,.45f,0});box(scene.bodies[1],{1.1f,.6f,.75f},{230,172,35,255});box(scene.bodies[2],{2.5f,.175f,.175f},{245,187,40,255});
   rlPushMatrix();transform(scene.bodies[1]);DrawCube({.3f,.2f,-.756f},1.15f,.55f,.02f,{49,126,167,255});DrawCube({.3f,.2f,.756f},1.15f,.55f,.02f,{49,126,167,255});rlPopMatrix();
   for(float z:{-1.3f,1.3f})for(float x:{-1.6f,1.6f})DrawCylinderEx(world(scene.bodies[0],{x,-.1f,z-.23f}),world(scene.bodies[0],{x,-.1f,z+.23f}),.8f,.8f,24,ORANGE);
   rlPushMatrix();transform(scene.bodies[0]);for(int i=0;i<256;i++){auto a=scene.nodes[i].p,b=scene.nodes[(i/128)*128+(i+1)%128].p;rlPushMatrix();rlTranslatef((a.x+b.x)*.5f,(a.y+b.y)*.5f-.1f,i<128?-1.3f:1.3f);rlRotatef(atan2f(b.y-a.y,b.x-a.x)*RAD2DEG,0,0,1);DrawCube({0,0,0},hypotf(b.x-a.x,b.y-a.y)*.94f,.07f,.65f,{65,78,92,255});rlPopMatrix();}rlPopMatrix();
   for(int i=4;i<28;i++){
    Color color=scene.targetPreset==1?(i>=19&&i<=22?Color{155,66,47,255}:i>=23&&i<=24?Color{120,73,58,255}:Color{223,190,137,255}):Color{163,190,198,255};
    box(scene.bodies[i],{scene.bodies[i].size.x,scene.bodies[i].size.y,scene.bodies[i].size.z},color);
   }
   DrawSphereEx(position(scene.bodies[3]),scene.bodies[3].size.x,16,20,{64,78,92,255});
   DrawLine3D(world(scene.bodies[2],{2.5f,0,0}),position(scene.bodies[3]),RAYWHITE);
   if(scene.doublePendulum){DrawSphereEx(position(scene.bodies[28]),.65f,16,20,{64,78,92,255});DrawLine3D(position(scene.bodies[3]),position(scene.bodies[28]),RAYWHITE);}
   scene.soft->draw(softWire);
   if(showTrails)for(size_t i=1;i<ballTrail.size();i++)DrawLine3D(ballTrail[i-1],ballTrail[i],ORANGE);
   if(showConstraints){DrawSphereWires(world(scene.bodies[0],{-.3f,.8f,0}),.12f,6,8,LIME);DrawSphereWires(world(scene.bodies[1],{.8f,.25f,0}),.12f,6,8,LIME);DrawSphereWires(world(scene.bodies[2],{2.5f,0,0}),.12f,6,8,LIME);DrawLine3D(world(scene.bodies[2],{2.5f,0,0}),position(scene.bodies[3]),YELLOW);if(scene.doublePendulum)DrawLine3D(position(scene.bodies[3]),position(scene.bodies[28]),YELLOW);}

   EndMode3D();rlImGuiEnd();bool finish=(verify&&totalSteps==testSteps)||(!verify&&smoke&&++frames>=120);
   if(targetCheck&&totalSteps==4){rlDrawRenderBatchActive();TakeScreenshot(scene.targetPreset==1?"gpu_house_start.png":scene.targetPreset==2?"gpu_foam_start.png":"gpu_towers_start.png");}
   if(captureRequested){rlDrawRenderBatchActive();TakeScreenshot("gpu_demo_capture.png");captureRequested=false;}
   if(finish){rlDrawRenderBatchActive();TakeScreenshot(targetCheck?(scene.targetPreset==1?"gpu_house_demolition.png":scene.targetPreset==2?"gpu_foam_impact.png":"gpu_towers_impact.png"):softCheck?"gpu_elastic_check.png":scene.doublePendulum?"gpu_double_pendulum.png":frictionCheck?"gpu_full_friction.png":restCheck?"gpu_full_rest.png":"gpu_full_crane.png");if(verify){printf("full_gpu_s=%.3f forward_m=%.6f turn_rad=%.6f mount_error=%.6f cable_error=%.6f belt_error=%.6f block_travel=%.6f cable_length=%.6f ball_block_contacts=%.0f floor_penetration=%.6f soft_strain=%.6f soft_ball_contacts=%u soft_rigid_contacts=%u soft_soft_contacts=%u soft_min_volume=%.6f inverted_tets=%d soft_ball_penetration=%.6f\n",time,straight,turn,maxMount,maxCable,maxBelt,maxBlockTravel,scene.state.targets.z,scene.state.diagnostics.x,maxPenetration,maxSoftStrain,scene.soft->bounds.sphere,scene.soft->bounds.box,scene.soft->bounds.soft,minSoftVolume,maxInverted,scene.soft->ballPenetration());result=!(straight>.05f&&fabsf(turn)>.05f&&maxMount<.03f&&maxCable<.04f&&maxBelt<.03f&&maxPenetration<.08f&&maxBlockTravel>.02f&&scene.state.targets.z<3.25f&&scene.state.diagnostics.x>0);if(restCheck)result=!(maxBlockTravel<(frictionCheck?.05f:.02f)&&maxMount<.03f&&maxCable<.04f&&maxPenetration<.08f&&scene.state.diagnostics.x==0);if(softCheck){double balance=scene.soft->reactionError(scene.bodies);printf("elastic_contact_reaction_relative_error=%.9g\n",balance);result=balance>=1e-5||!(scene.soft->bounds.sphere>0&&scene.soft->bounds.box>0&&scene.soft->bounds.soft>0&&maxSoftStrain>.005f&&maxSoftStrain<1.5f&&maxCable<.04f&&maxMount<.03f&&scene.soft->ballPenetration()<.05f&&maxInverted==0&&minSoftVolume>.05f);}}}
   if(targetCheck&&finish){int broken=0;float opening=0,angle=0;for(int i=1;i<24;i++){broken+=scene.panelJoints[i].info.y==0;opening=std::max(opening,scene.panelJoints[i].info.z);angle=std::max(angle,scene.panelJoints[i].info.w);}
    if(scene.targetPreset==1)printf("house_broken_connections=%d peak_opening_m=%.9g peak_angle_rad=%.9g\n",broken,opening,angle);
    int displaced=0;for(int i=4;i<28;i++)if(Vector3Distance(position(scene.bodies[i]),scene.targetStarts[i-4])>.3f)displaced++;
    result=!(maxCable<.04f&&maxMount<.03f&&maxPenetration<.08f&&maxInverted==0&&minSoftVolume>.05f&&(scene.targetPreset==1?(restCheck?(scene.state.diagnostics.x==0&&displaced<=2&&broken==0):(scene.state.diagnostics.x>0&&displaced>=3&&broken>0)):(scene.soft->bounds.sphere>0&&maxSoftStrain>.05f)));
    printf("destruction_pass=%d preset=%d moved_pieces=%d\n",result==0,scene.targetPreset,displaced);
   }
   if(demoCheck&&finish){result=!(std::isfinite(scene.bodies[0].p.x)&&straight>.05f&&fabsf(turn)>.05f&&maxMount<.03f&&maxCable<.04f&&scene.state.diagnostics.x>0);printf("guided_demo_pass=%d ticks=%d\n",result==0,totalSteps);}
   recorder.frame();
   EndDrawing();if(finish)break;
  }
  if(!recorder.finish())throw std::runtime_error("Video encoding failed");
 }
 rlImGuiShutdown();CloseWindow();return result;
}
int main(int argc,char** argv){try{int result=run(argc,argv);if(IsWindowReady())CloseWindow();return result;}catch(const std::exception& e){fprintf(stderr,"Full GPU simulation failed: %s\n",e.what());if(IsWindowReady())CloseWindow();return 1;}}
