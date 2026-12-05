#undef NDEBUG
#include <cassert>
#include <iostream>
#include <bspline_opt/trajectory_quality.h>
using namespace ego_planner::quality;
int main() {
  Guide guide;
  guide.append({0,0,0}); guide.append({0,0,0}); guide.append({1,0,0});
  assert(guide.p.size()==2 && guide.length()==1.);
  Settings w;
  auto make=[](const std::vector<double>& x) {
    std::vector<double> q;
    for(double v:x) {q.push_back(v);q.push_back(0.);q.push_back(0.);}
    return q;
  };
  auto regular=make({0,0,0,.2,.4,.6,.8,1,1,1});
  auto folded=make({0,0,0,.6,.2,.1,.8,1,1,1});
  auto clustered=make({0,0,0,.01,.01,.01,.9,1,1,1});
  const auto eval=[&](const std::vector<double>& q,double *g=nullptr) {
    return evaluate(q.data(),static_cast<int>(q.size()/3),.65,guide,w,.3,g);
  };
  auto a=eval(regular),b=eval(folded),c=eval(clustered);
  assert(a.valid && b.valid && c.valid);
  assert(b.backward_m>a.backward_m && b.length_m>a.length_m && b.score(w)>a.score(w));
  assert(c.distribution>a.distribution && c.progress>a.progress && c.score(w)>a.score(w));
  // Finite differences on a genuinely 3D, folded candidate away from hinge
  // boundaries. Check the same weighted objective returned to L-BFGS.
  folded[10]=.04; folded[14]=-.03; folded[16]=.08;
  std::vector<double> gradient(folded.size(),0.);
  assert(eval(folded,gradient.data()).valid);
  double max_error=0.;
  for(size_t i=9;i<folded.size()-9;++i) {
    auto lo=folded,hi=folded; lo[i]-=1e-6; hi[i]+=1e-6;
    const double numerical=(eval(hi).score(w)-eval(lo).score(w))/2e-6;
    max_error=std::max(max_error,std::abs(numerical-gradient[i]));
    assert(std::abs(numerical-gradient[i])<2e-5);
  }
  guide.directional=false;
  auto d=eval(folded);
  assert(d.valid && d.backtracking==0 && d.progress>=0 && d.length_m>0);
  assert(eval(clustered).progress>eval(regular).progress);
  std::fill(gradient.begin(),gradient.end(),0.);
  assert(eval(folded,gradient.data()).valid);
  for(size_t i=9;i<folded.size()-9;++i) {
    auto lo=folded,hi=folded; lo[i]-=1e-6; hi[i]+=1e-6;
    const double numerical=(eval(hi).score(w)-eval(lo).score(w))/2e-6;
    max_error=std::max(max_error,std::abs(numerical-gradient[i]));
    assert(std::abs(numerical-gradient[i])<2e-5);
  }
  assert(!evaluate(regular.data(),10,0.,guide,w,.3).valid);
  std::cout<<"gradient max error="<<max_error<<"; regular="<<a.score(w)
           <<"; folded="<<b.score(w)<<"; clustered="<<c.score(w)<<"\n";
}
