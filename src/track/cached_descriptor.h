#pragma once
#include "chrono/solver/ChSystemDescriptor.h"
#include <Eigen/Sparse>
#include <vector>

// Cache factors of the same Schur operator once per descriptor insertion/step.
// No approximation, persistent contact cache, or change to the BB iterations.
class CachedTrackDescriptor : public chrono::ChSystemDescriptor {
 using Sparse=Eigen::SparseMatrix<double>;
 using RowSparse=Eigen::SparseMatrix<double,Eigen::RowMajor>;
 RowSparse jacobian,response;
 chrono::ChVectorDynamic<> compliance;
 chrono::ChVectorDynamic<> state;
 bool dirty=true;
 public:
 void BeginInsertion() override {chrono::ChSystemDescriptor::BeginInsertion();dirty=true;}
 void SchurComplementProduct(chrono::ChVectorDynamic<>& result,
  const chrono::ChVectorDynamic<>& lambda,std::vector<bool>* enabled=nullptr) override {
  if(enabled||!GetKRMBlocks().empty()){
   chrono::ChSystemDescriptor::SchurComplementProduct(result,lambda,enabled);return;
  }
  auto& variables=GetVariables();auto& constraints=GetConstraints();
  if(dirty){
   int nc=CountActiveConstraints(),nv=CountActiveVariables();
   chrono::ChSparseMatrix jac(nc,nv);
   jac.reserve(Eigen::VectorXi::Constant(nc,18));
   for(auto* c:constraints)if(c->IsActive())c->PasteJacobianInto(jac,c->GetOffset(),0);
   jac.prune(0.0);jac.makeCompressed();
   Sparse j=jac;
   std::vector<Eigen::Triplet<double>> values;values.reserve(nv*6);
   for(auto* v:variables)if(v->IsActive()){
    int n=v->GetDOF(),offset=v->GetOffset();
    chrono::ChVectorDynamic<> basis(n),column(n);
    for(int col=0;col<n;col++){
     basis.setZero();basis[col]=1;
     v->ComputeMassInverseTimesVector(column,basis);
     for(int row=0;row<n;row++)if(column[row]!=0)values.emplace_back(offset+row,offset+col,column[row]);
    }
   }
   Sparse inverse(nv,nv);inverse.setFromTriplets(values.begin(),values.end());
   response=inverse*Sparse(j.transpose());response.prune(0.0);jacobian=j;
   compliance.setZero(nc);
   for(auto* c:constraints)if(c->IsActive())compliance[c->GetOffset()]=c->GetComplianceTerm();
   state.resize(nv);dirty=false;
  }
  state.noalias()=response*lambda;
  result.noalias()=jacobian*state;
  result+=compliance.cwiseProduct(lambda);
  // Preserve Chrono's documented scratch-state side effect as well as the product.
  for(auto* v:variables)if(v->IsActive())v->State()=state.segment(v->GetOffset(),v->GetDOF());
 }
};
