#include "track/rig.h"
#include <chrono>
#include <iostream>
int main(){
 setenv("WRECKING_CPU_THREADS","4",1);setenv("WRECKING_CACHED_SOLVER","0",1);
 TrackRig rig(true,true,true);
 for(int i=0;i<120;i++)rig.tick(1.0/2000);
 auto descriptor=std::dynamic_pointer_cast<ParallelTrackDescriptor>(rig.sys.GetSystemDescriptor());
 if(!descriptor){std::cerr<<"No parallel descriptor; threads="<<rig.sys.GetNumThreadsChrono()<<" hardware="<<std::thread::hardware_concurrency()<<"\n";return 1;}
 chrono::ChVectorDynamic<> lambda(descriptor->CountActiveConstraints()),serial,parallel;
 for(int i=0;i<lambda.size();i++)lambda[i]=sin(i*.17);
 descriptor->SchurComplementProduct(parallel,lambda);
 descriptor->chrono::ChSystemDescriptor::SchurComplementProduct(serial,lambda);
 double error=(serial-parallel).norm()/std::max(1.0,serial.norm());
 std::cout<<"relative_product_error="<<error<<" constraints="<<lambda.size()<<"\n";
 if(error>1e-11)return 1;
 auto measure=[&](bool useParallel){
  auto start=std::chrono::steady_clock::now();
  for(int i=0;i<1000;i++){
   if(useParallel)descriptor->SchurComplementProduct(parallel,lambda);
   else descriptor->chrono::ChSystemDescriptor::SchurComplementProduct(serial,lambda);
  }
  return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
 };
 double serialMs=measure(false),parallelMs=measure(true);
 std::cout<<"1000_products_serial_ms="<<serialMs<<" parallel_ms="<<parallelMs<<"\n";
 return 0;
}
