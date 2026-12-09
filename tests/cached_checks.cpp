#include "track/rig.h"
#include <iostream>
int main(){
 setenv("WRECKING_CPU_THREADS","1",1);setenv("WRECKING_CACHED_SOLVER","1",1);
 TrackRig rig(true,true,true);
 double worstProduct=0,worstState=0;
 for(int phase=0;phase<3;phase++){
  for(int i=0;i<80;i++)rig.tick(.0005);
  auto descriptor=std::dynamic_pointer_cast<CachedTrackDescriptor>(rig.sys.GetSystemDescriptor());
  if(!descriptor)return 1;
  for(int test=0;test<4;test++){
   chrono::ChVectorDynamic<> lambda(descriptor->CountActiveConstraints()),cached,reference;
   for(int i=0;i<lambda.size();i++)lambda[i]=test==0?0:sin(i*.17+test)*(test==3?10000:1);
   descriptor->SchurComplementProduct(cached,lambda);
   std::vector<chrono::ChVectorDynamic<>> states;
   for(auto* v:descriptor->GetVariables())if(v->IsActive())states.push_back(v->State());
   descriptor->chrono::ChSystemDescriptor::SchurComplementProduct(reference,lambda);
   double error=(cached-reference).norm()/std::max(1.0,reference.norm());
   worstProduct=std::max(worstProduct,error);
   int at=0;
   for(auto* v:descriptor->GetVariables())if(v->IsActive()){
    double e=(states[at++]-v->State()).norm()/std::max(1.0,v->State().norm());
    worstState=std::max(worstState,e);
   }
  }
 }
 std::cout<<"cached_product_relative_error="<<worstProduct<<" scratch_state_relative_error="<<worstState<<"\n";
 return worstProduct<1e-11&&worstState<1e-11?0:1;
}
