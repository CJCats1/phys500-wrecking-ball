#pragma once
#include <vector>
#include <memory>
struct SoftNode {V4 p,v,old,predicted;};
struct SoftHit {V4 a,b,c,d,bodyP,bodyR;int ids[4];};
struct SoftBounds {V4 bounds[36];unsigned sphere=0,box=0,soft=0,reserved=0;};
static_assert(sizeof(SoftNode)==64&&sizeof(SoftHit)==112&&sizeof(SoftBounds)==592);
struct SoftField {
 static constexpr int maxCubes=12;
 std::vector<SoftNode> nodes;SoftBounds bounds{};
 unsigned program=0,input=0,output=0,contacts=0,boundsBuffer=0;
 int phaseLocation,hLocation,doubleLocation,cubesLocation,kLocation,dLocation,gLocation,subLocation;
 int layout=0;int count=12;bool anchored=false,check=false;float stiffness=2000,damping=10,gravity=1;
 double step=1.0/240;
 float minVolumeRatio=1;int invertedTetrahedra=0;
 float maxStrain=0;double springEnergy=0,kineticEnergy=0;
 SoftField(){
  std::ifstream full(GPU_FULL_SHADER_PATH),part(GPU_SOFT_SHADER_PATH);std::stringstream a,c;a<<full.rdbuf();c<<part.rdbuf();
  std::string text=a.str();auto position=text.find("void main(){");if(!full||!part||position==std::string::npos)throw std::runtime_error("Cannot load elastic GPU shader");
  text=text.substr(0,position)+c.str();auto shader=rlCompileShader(text.c_str(),RL_COMPUTE_SHADER);program=rlLoadComputeShaderProgram(shader);glDeleteShader(shader);
  if(!program)throw std::runtime_error("Elastic GPU shader failed to compile");
  phaseLocation=glGetUniformLocation(program,"phase");hLocation=glGetUniformLocation(program,"h");doubleLocation=glGetUniformLocation(program,"doublePendulum");cubesLocation=glGetUniformLocation(program,"cubes");kLocation=glGetUniformLocation(program,"stiffness");dLocation=glGetUniformLocation(program,"damping");gLocation=glGetUniformLocation(program,"gravityScale");subLocation=glGetUniformLocation(program,"substep");
  nodes.resize(maxCubes*27);input=rlLoadShaderBuffer(nodes.size()*sizeof(SoftNode),nodes.data(),RL_DYNAMIC_COPY);output=rlLoadShaderBuffer(nodes.size()*sizeof(SoftNode),nodes.data(),RL_DYNAMIC_COPY);
  contacts=rlLoadShaderBuffer((12*96+324*29+324*12)*sizeof(SoftHit),nullptr,RL_DYNAMIC_COPY);boundsBuffer=rlLoadShaderBuffer(sizeof(bounds),&bounds,RL_DYNAMIC_COPY);
 }
 ~SoftField(){for(auto id:{input,output,contacts,boundsBuffer})if(id)rlUnloadShaderBuffer(id);if(program)rlUnloadShaderProgram(program);}
 static int index(int x,int y,int z){return x+3*y+9*z;}
 static std::array<int,3> face(int t){
  int face=t/8,cell=t%8/2,u=cell%2,v=cell/2;std::array<int,4> q;
  if(face<2){int x=face?2:0;q={index(x,u,v),index(x,u+1,v),index(x,u+1,v+1),index(x,u,v+1)};}
  else if(face<4){int y=face==3?2:0;q={index(u,y,v),index(u,y,v+1),index(u+1,y,v+1),index(u+1,y,v)};}
  else{int z=face==5?2:0;q={index(u,v,z),index(u+1,v,z),index(u+1,v+1,z),index(u,v+1,z)};}
  std::array<int,3> r=t%2==0?std::array<int,3>{q[0],q[1],q[2]}:std::array<int,3>{q[0],q[2],q[3]};if(face%2==0)std::swap(r[1],r[2]);return r;
 }
 void reset(){
  bounds={};nodes.assign(maxCubes*27,{});
  for(int cube=0;cube<count;cube++){
   Vector3 center={3.6f+(cube%4)*1.5f,1.0f,-3.2f-(cube/4)*1.5f};
   if(layout==1){if(cube<4)center={6.9f+(cube%2)*1.3f,.63f,(cube/2?1.f:-1.f)*.65f};else center={6.f+(cube%4)*1.3f,.63f,-3.4f-(cube/4-1)*1.3f};}
   if(layout==2)center={5.8f,.63f+(cube/4)*1.25f,(cube%4-1.5f)*1.25f};
   if(layout==3)center={5.8f+(cube%4/2)*1.55f,.63f+(cube/4)*1.25f,(cube%2?1.f:-1.f)*1.05f};
   if(check){if(cube==0)center={4.6f,.65f,0};if(cube==1)center={2.5f,.65f,-3.5f};if(cube==2)center={2.5f,2.2f,-3.5f};}
   if(anchored){center.y=.615f;if(check&&cube==2)center.z-=1.5f;}
   for(int z=0;z<3;z++)for(int y=0;y<3;y++)for(int x=0;x<3;x++){
    auto& n=nodes[cube*27+index(x,y,z)];n.p={center.x+(x-1)*.6f,center.y+(y-1)*.6f,center.z+(z-1)*.6f,anchored&&y==0?0:27.0f/80};n.old=n.p;n.predicted=n.p;
   }
  }
  rlUpdateShaderBuffer(input,nodes.data(),nodes.size()*sizeof(SoftNode),0);rlUpdateShaderBuffer(output,nodes.data(),nodes.size()*sizeof(SoftNode),0);rlUpdateShaderBuffer(boundsBuffer,&bounds,sizeof(bounds),0);
 }
 void bind(unsigned body,bool doublePendulum,bool update=true){
  glUseProgram(program);if(update){glUniform1f(hLocation,step);glUniform1i(doubleLocation,doublePendulum);
  glUniform1i(cubesLocation,count);glUniform1f(kLocation,stiffness);glUniform1f(dLocation,damping);glUniform1f(gLocation,gravity);}
  rlBindShaderBuffer(body,0);rlBindShaderBuffer(boundsBuffer,1);rlBindShaderBuffer(input,5);rlBindShaderBuffer(output,6);rlBindShaderBuffer(contacts,7);
 }
 void dispatch(int phase,int number){glUniform1i(phaseLocation,phase);rlComputeShaderDispatch((number+63)/64,1,1);glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);}
 void predict(unsigned body,bool useDouble){
  if(!count)return;
  for(int k=0;k<8;k++){bind(body,useDouble,k==0);glUniform1i(subLocation,k);dispatch(8,count*27);std::swap(input,output);}
 }
 void collide(unsigned body,bool useDouble){
  if(!count)return;bind(body,useDouble,false);dispatch(9,count);dispatch(10,count*96+count*27*29+count*27*count);dispatch(11,count*27);dispatch(12,29);std::swap(input,output);
 }
 void finish(unsigned body,bool useDouble){if(!count)return;bind(body,useDouble,false);dispatch(13,count*27);std::swap(input,output);}
 void read(){
  if(!count){minVolumeRatio=1;invertedTetrahedra=0;maxStrain=0;springEnergy=kineticEnergy=0;return;}
  glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);rlReadShaderBuffer(input,nodes.data(),count*27*sizeof(SoftNode),0);rlReadShaderBuffer(boundsBuffer,&bounds,sizeof(bounds),0);
  volumeDiagnostics();maxStrain=0;springEnergy=kineticEnergy=0;
  for(int cube=0;cube<count;cube++)for(int i=0;i<27;i++){
   auto& n=nodes[cube*27+i];if(!std::isfinite(n.p.x)||!std::isfinite(n.p.y)||!std::isfinite(n.p.z)||!std::isfinite(n.v.x)||!std::isfinite(n.v.y)||!std::isfinite(n.v.z))throw std::runtime_error("Nonfinite elastic cube state");
   if(n.p.w>0)kineticEnergy+=(n.v.x*n.v.x+n.v.y*n.v.y+n.v.z*n.v.z)/(2*n.p.w);
   int x=i%3,y=i/3%3,z=i/9;
   for(int dz=-1;dz<=1;dz++)for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
    int xx=x+dx,yy=y+dy,zz=z+dz;if(xx<0||xx>2||yy<0||yy>2||zz<0||zz>2)continue;int j=index(xx,yy,zz);if(j<=i)continue;
    auto p=nodes[cube*27+j].p;float length=Vector3Length({p.x-n.p.x,p.y-n.p.y,p.z-n.p.z});float rest=.6f*sqrtf(dx*dx+dy*dy+dz*dz);float stretch=length-rest;maxStrain=std::max(maxStrain,fabsf(stretch)/rest);springEnergy+=.5*stiffness*stretch*stretch;
   }
  }
 }
 double reactionError(const std::array<Rigid,29>& bodies){
  int size=count*96+count*27*29+count*27*count;std::vector<SoftHit> data(size);glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);rlReadShaderBuffer(contacts,data.data(),data.size()*sizeof(SoftHit),0);double maximum=0;
  for(auto& hit:data){Vector3 sum{};double scale=1;bool fixed=false;
   V4 delta[4]={hit.a,hit.b,hit.c,hit.d};for(int k=0;k<4;k++){int i=hit.ids[k];if(i<0)continue;if(nodes[i].p.w==0){fixed=true;continue;}Vector3 impulse{delta[k].x/nodes[i].p.w,delta[k].y/nodes[i].p.w,delta[k].z/nodes[i].p.w};sum=Vector3Add(sum,impulse);scale+=Vector3Length(impulse);}
   int body=int(hit.bodyP.w)-1;if(body>=0){Vector3 impulse{hit.bodyP.x/bodies[body].p.w,hit.bodyP.y/bodies[body].p.w,hit.bodyP.z/bodies[body].p.w};sum=Vector3Add(sum,impulse);scale+=Vector3Length(impulse);}
   if(!fixed)maximum=std::max(maximum,Vector3Length(sum)/scale);
  }return maximum;
 }
 float ballPenetration()const{float depth;std::memcpy(&depth,&bounds.reserved,sizeof(depth));return depth;}
 void volumeDiagnostics(){
  minVolumeRatio=count?1e20f:1;invertedTetrahedra=0;
  const int tetra[6][4]={{0,1,3,7},{0,3,2,7},{0,2,6,7},{0,6,4,7},{0,4,5,7},{0,5,1,7}};
  for(int cube=0;cube<count;cube++)for(int z=0;z<2;z++)for(int y=0;y<2;y++)for(int x=0;x<2;x++){
   Vector3 p[8];for(int k=0;k<8;k++){auto a=nodes[cube*27+index(x+(k&1),y+((k>>1)&1),z+((k>>2)&1))].p;p[k]={a.x,a.y,a.z};}
   for(auto& t:tetra){float ratio=Vector3DotProduct(Vector3CrossProduct(Vector3Subtract(p[t[1]],p[t[0]]),Vector3Subtract(p[t[2]],p[t[0]])),Vector3Subtract(p[t[3]],p[t[0]]))/.216f;minVolumeRatio=std::min(minVolumeRatio,ratio);if(ratio<=0)invertedTetrahedra++;}
  }
 }
 void draw(bool wireframe){
  rlBegin(RL_TRIANGLES);
  for(int cube=0;cube<count;cube++)for(int t=0;t<48;t++){
   auto ids=face(t);Vector3 p[3];for(int k=0;k<3;k++){auto n=nodes[cube*27+ids[k]].p;p[k]={n.x,n.y,n.z};}
   auto n=Vector3Normalize(Vector3CrossProduct(Vector3Subtract(p[1],p[0]),Vector3Subtract(p[2],p[0])));float light=.45f+.55f*fmaxf(0,Vector3DotProduct(n,Vector3Normalize({-.3f,1,.5f})));
   Color color=layout?((cube%3==0)?Color{84,198,199,255}:(cube%3==1)?Color{232,146,91,255}:Color{177,129,218,255}):Color{65,205,155,255};
   rlColor4ub(color.r*light,color.g*light,color.b*light,255);rlNormal3f(n.x,n.y,n.z);for(auto v:p)rlVertex3f(v.x,v.y,v.z);
  }rlEnd();
  if(wireframe)for(int cube=0;cube<count;cube++)for(int t=0;t<48;t++){auto ids=face(t);for(int k=0;k<3;k++){auto a=nodes[cube*27+ids[k]].p,c=nodes[cube*27+ids[(k+1)%3]].p;DrawLine3D({a.x,a.y,a.z},{c.x,c.y,c.z},{20,60,45,255});}}
 }
};
inline bool verifyElasticSprings(SoftField& field,unsigned body){
 field.count=1;field.anchored=false;field.check=false;field.gravity=0;field.reset();
 auto initial=field.nodes;
 for(int i=0;i<27;i++){int x=i%3,y=i/3%3,z=i/9;initial[i].p={float((x-1)*.6),10+float((y-1)*.6),float((z-1)*.6),27.0f/80};initial[i].old=initial[i].predicted=initial[i].p;initial[i].v={};}
 auto upload=[&](){rlUpdateShaderBuffer(field.input,initial.data(),initial.size()*sizeof(SoftNode),0);rlUpdateShaderBuffer(field.output,initial.data(),initial.size()*sizeof(SoftNode),0);};
 upload();field.bind(body,false);glUniform1i(glGetUniformLocation(field.program,"substep"),0);field.dispatch(8,27);std::swap(field.input,field.output);field.read();double restSpeed=0;
 for(int i=0;i<27;i++)restSpeed=std::max(restSpeed,double(Vector3Length({field.nodes[i].v.x,field.nodes[i].v.y,field.nodes[i].v.z})));
 initial[13].p.y+=.02f;initial[13].old=initial[13].predicted=initial[13].p;upload();
 std::array<Vector3,27> expected{};
 for(int i=0;i<27;i++){
  int x=i%3,y=i/3%3,z=i/9;Vector3 force{};auto a=initial[i].p;
  for(int dz=-1;dz<=1;dz++)for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
   int xx=x+dx,yy=y+dy,zz=z+dz;if(xx<0||xx>2||yy<0||yy>2||zz<0||zz>2||(dx==0&&dy==0&&dz==0))continue;
   auto b=initial[SoftField::index(xx,yy,zz)].p;Vector3 delta{b.x-a.x,b.y-a.y,b.z-a.z};float length=Vector3Length(delta),rest=.6f*sqrtf(dx*dx+dy*dy+dz*dz);
   force=Vector3Add(force,Vector3Scale(delta,field.stiffness*(length-rest)/length));
  }
  expected[i]=Vector3Scale(force,a.w/1920);
 }
 field.bind(body,false);glUniform1i(glGetUniformLocation(field.program,"substep"),0);field.dispatch(8,27);std::swap(field.input,field.output);field.read();float error=0;Vector3 momentum{};
 for(int i=0;i<27;i++){auto v=field.nodes[i].v;error=std::max(error,Vector3Length(Vector3Subtract({v.x,v.y,v.z},expected[i])));momentum=Vector3Add(momentum,Vector3Scale({v.x,v.y,v.z},1/field.nodes[i].p.w));}
 upload();field.read();double before=field.springEnergy+field.kineticEnergy;Vector3 centerBefore{};
 for(int i=0;i<27;i++)centerBefore=Vector3Add(centerBefore,{field.nodes[i].p.x/27,field.nodes[i].p.y/27,field.nodes[i].p.z/27});
 for(int k=0;k<120;k++)field.predict(body,false);field.read();double after=field.springEnergy+field.kineticEnergy;Vector3 centerAfter{};
 for(int i=0;i<27;i++)centerAfter=Vector3Add(centerAfter,{field.nodes[i].p.x/27,field.nodes[i].p.y/27,field.nodes[i].p.z/27});
 double drift=Vector3Distance(centerBefore,centerAfter);
 printf("elastic_rest_speed=%.9g force_step_error=%.9g momentum_error=%.9g energy_initial=%.9g energy_final=%.9g COM_drift=%.9g\n",restSpeed,error,Vector3Length(momentum),before,after,drift);
 bool basePassed=restSpeed<1e-4&&error<1e-4&&Vector3Length(momentum)<.001&&after<before*.8&&drift<.001;
 // One spring: reduced mass is 1/2 kg, so omega=sqrt(2k).
 auto period=[&](double tick){
  field.step=tick;field.damping=0;for(auto& n:initial)n={};
  initial[0].p={-.005f,10,0,1};initial[1].p={.605f,10,0,1};for(auto& n:initial)n.old=n.predicted=n.p;upload();
  glUseProgram(field.program);glUniform1i(glGetUniformLocation(field.program,"pairTest"),1);
  double first=-1,second=-1;float previous=.01f;
  for(int k=0;k<1000;k++){
   field.bind(body,false);glUniform1i(glGetUniformLocation(field.program,"substep"),0);field.dispatch(8,27);std::swap(field.input,field.output);
   glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);rlReadShaderBuffer(field.input,field.nodes.data(),2*sizeof(SoftNode),0);
   float stretch=field.nodes[1].p.x-field.nodes[0].p.x-.6f;
   if(previous>0&&stretch<=0){if(first<0)first=(k+1)*tick/8;else{second=(k+1)*tick/8;break;}}previous=stretch;
  }return second-first;
 };
 double coarse=period(1.0/240),fine=period(1.0/480),analytic=2*3.141592653589793/std::sqrt(2*field.stiffness);
 glUseProgram(field.program);glUniform1i(glGetUniformLocation(field.program,"pairTest"),0);field.step=1.0/240;field.damping=10;
 auto compression=[&](float load){
  field.reset();initial=field.nodes;
  for(int i=0;i<27;i++){int x=i%3,y=i/3%3,z=i/9;initial[i].p={float((x-1)*.6),1+float((y-1)*.6),float((z-1)*.6),y==0?0:27.0f/80};initial[i].v={};initial[i].old=initial[i].predicted=initial[i].p;}upload();
  glUseProgram(field.program);glUniform1f(glGetUniformLocation(field.program,"compressionLoad"),load);
  for(int k=0;k<480;k++)field.predict(body,false);field.read();double distance=0;
  for(int i=0;i<27;i++)if(i/3%3==2)distance+=initial[i].p.y-field.nodes[i].p.y;
  return distance/9;
 };
 double low=compression(20),high=compression(40),ratio=high/low;
 printf("elastic_period_coarse=%.9g fine=%.9g analytic=%.9g compression20_m=%.9g compression40_m=%.9g ratio=%.9g\n",coarse,fine,analytic,low,high,ratio);
 return basePassed&&std::abs(coarse-analytic)/analytic<.02&&std::abs(fine-analytic)/analytic<.02&&low>0&&ratio>1.8&&ratio<2.2;
}
