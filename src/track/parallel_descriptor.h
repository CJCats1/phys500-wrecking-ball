#pragma once
#include "chrono/solver/ChSystemDescriptor.h"
#include <Eigen/Sparse>

// Parallel gather formulation of the BB solver's Schur product. No two workers
// write a body's state. J is rebuilt after every descriptor insertion (step).
class ParallelTrackDescriptor : public chrono::ChSystemDescriptor {
 using RowMatrix=Eigen::SparseMatrix<double,Eigen::RowMajor>;
 using ColMatrix=Eigen::SparseMatrix<double,Eigen::ColMajor>;
 RowMatrix rows;
 ColMatrix columns;
 chrono::ChVectorDynamic<> force;
 bool dirty=true;
 int threads;
 public:
 explicit ParallelTrackDescriptor(int n):threads(n){}
 void BeginInsertion() override {chrono::ChSystemDescriptor::BeginInsertion();dirty=true;}
 void SchurComplementProduct(chrono::ChVectorDynamic<>& result,
   const chrono::ChVectorDynamic<>& lambda,std::vector<bool>* enabled=nullptr) override {
  // Retain Chrono's implementation for optional masking and non-diagonal KRM.
  if(enabled||!GetKRMBlocks().empty()){
   chrono::ChSystemDescriptor::SchurComplementProduct(result,lambda,enabled);return;
  }
  auto& constraints=GetConstraints();auto& variables=GetVariables();
  if(dirty){
   chrono::ChSparseMatrix jacobian(CountActiveConstraints(),CountActiveVariables());
   for(auto* c:constraints)if(c->IsActive())c->PasteJacobianInto(jacobian,c->GetOffset(),0);
   jacobian.makeCompressed();rows=jacobian;columns=jacobian;
   force.resize(columns.cols());dirty=false;
  }
  result.setZero(rows.rows());
  // J^T lambda -> per-body inverse mass -> J v + compliance*lambda.
  // Separate worksharing barriers preserve the dependencies between stages.
  #pragma omp parallel num_threads(threads)
  {
   #pragma omp for schedule(static)
   for(int j=0;j<columns.cols();j++){
    double sum=0;for(ColMatrix::InnerIterator it(columns,j);it;++it)sum+=it.value()*lambda[it.row()];
    force[j]=sum;
   }
   #pragma omp for schedule(static)
   for(int j=0;j<int(variables.size());j++){
    auto* v=variables[j];if(v->IsActive())
     v->ComputeMassInverseTimesVector(v->State(),force.segment(v->GetOffset(),v->GetDOF()));
   }
   #pragma omp for schedule(static)
   for(int j=0;j<int(constraints.size());j++){
    auto* c=constraints[j];if(!c->IsActive())continue;
    int row=c->GetOffset();double sum=c->GetComplianceTerm()*lambda[row];
    // Read body state through Chrono to avoid another global state gather.
    result[row]=sum+c->ComputeJacobianTimesState();
   }
  }
 }
};
