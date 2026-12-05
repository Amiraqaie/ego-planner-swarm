#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace ego_planner {
namespace quality {
using Vec=std::array<double,3>;
inline Vec add(const Vec&a,const Vec&b){return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
inline Vec sub(const Vec&a,const Vec&b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
inline Vec mul(const Vec&a,double x){return {a[0]*x,a[1]*x,a[2]*x};}
inline double dot(const Vec&a,const Vec&b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline double norm(const Vec&a){return std::sqrt(dot(a,a));}
inline bool finite(const Vec&a){return std::isfinite(a[0])&&std::isfinite(a[1])&&std::isfinite(a[2]);}
struct Guide {
  std::vector<Vec> p;
  std::vector<double> arc;
  bool directional=true;
  double length() const {return arc.empty()?0.:arc.back();}
  void append(const Vec& v) {
    if(!finite(v)) return;
    if(p.empty()){p.push_back(v);arc.push_back(0.);return;}
    const double d=norm(sub(v,p.back()));
    if(std::isfinite(d)&&d>1e-8){p.push_back(v);arc.push_back(arc.back()+d);}
  }
  Vec at(double s) const {
    if(p.size()<2) return {};
    s=std::clamp(s,0.,length());
    const auto it=std::upper_bound(arc.begin(),arc.end(),s);
    const size_t j=std::min(p.size()-1,static_cast<size_t>(it-arc.begin()));
    const double f=(s-arc[j-1])/(arc[j]-arc[j-1]);
    return add(p[j-1],mul(sub(p[j],p[j-1]),f));
  }
};
struct Settings {
  bool enabled=true, diagnostics=true;
  double backtracking=1., distribution=.5, length=.1, progress=1.;
  double window=2., fraction=.6, threshold=.03, budget_ms=20.;
};
struct Metrics {
  double backtracking=0.,distribution=0.,length_ratio=0.,progress=0.;
  double backward_m=0.,length_m=0.,min_window_m=0.,max_stagnation_s=0.;
  bool valid=false;
  double score(const Settings&w) const {
    return w.backtracking*backtracking+w.distribution*distribution+w.length*length_ratio+w.progress*progress;
  }
  double defect(const Settings&w) const {
    return w.backtracking*backtracking+w.distribution*distribution+
           w.length*std::max(0.,length_ratio-1.)+w.progress*progress;
  }
};
// Uniform cubic position samples, two per span, with analytic Jacobian.
// Reference association is fixed by ordered arc fraction, not nearest
// projection. Thus line search differentiates a fixed objective. The
// guide is advisory: reversals, detours and stops remain permitted.
struct Sample {int i; std::array<double,4> b; Vec p;};
inline Sample sample(const double*q,int spans,double z) {
  const int i=std::min(spans-1,static_cast<int>(z));
  const double u=z-i,u2=u*u,u3=u2*u,a=1-u;
  Sample s{i,{a*a*a/6.,(3*u3-6*u2+4)/6.,(-3*u3+3*u2+3*u+1)/6.,u3/6.},{}};
  for(int j=0;j<4;++j) for(int k=0;k<3;++k) s.p[k]+=s.b[j]*q[3*(i+j)+k];
  return s;
}
inline void accumulate(double*g,const Sample&s,const Vec&v) {
  if(g) for(int j=0;j<4;++j) for(int k=0;k<3;++k) g[3*(s.i+j)+k]+=s.b[j]*v[k];
}
inline Metrics evaluate(const double*q,int n,double dt,const Guide&guide,
                        const Settings&w,double vmax,double*g=nullptr) {
  Metrics m;
  if(!q||n<7||n>4099||!std::isfinite(dt)||dt<=0||!std::isfinite(vmax)||vmax<=0||
     !std::isfinite(guide.length())||guide.length()<1e-6) return m;
  for(int i=0;i<3*n;++i) if(!std::isfinite(q[i])) return m;
  const int spans=n-3,M=2*spans;
  const double step=guide.length()/M, scale=std::max(step,.025);
  const double cp_scale=std::max(2*step,.05), h=dt/2.;
  const double eps=1e-8;
  std::vector<Sample> samples;
  samples.reserve(M+1);
  for(int k=0;k<=M;++k) samples.push_back(sample(q,spans,k*.5));
  std::vector<Vec> dir(M),edge_grad(M);
  std::vector<double> signed_step(M,0.), desired(M,0.),prefix(M+1,0.),target_prefix(M+1,0.);
  double stationary=0;
  Vec prev=guide.at(0.);
  for(int k=0;k<M;++k) {
    const Vec r=guide.at((k+1)*step), dr=sub(r,prev), d=sub(samples[k+1].p,samples[k].p);
    prev=r;
    const double l=norm(d), rl=norm(dr);
    if(!std::isfinite(l)||!std::isfinite(rl)) return Metrics{};
    m.length_m+=l;
    const double smooth_l=std::sqrt(l*l+eps*eps);
    edge_grad[k]=mul(d,w.length/(guide.length()*smooth_l));
    if(l/h<.02) {stationary+=h;m.max_stagnation_s=std::max(m.max_stagnation_s,stationary);}
    else stationary=0;
    if(guide.directional&&rl>1e-8) {
      dir[k]=mul(dr,1./rl);
      signed_step[k]=dot(d,dir[k]);
      const double back=std::max(0.,-signed_step[k]);
      m.backward_m+=back;
      m.backtracking+=back*back/(M*scale*scale);
      if(back>0) edge_grad[k]=add(edge_grad[k],mul(dir[k],-2*w.backtracking*back/(M*scale*scale)));

    }
    // Taper progress demand at the start/end to avoid penalizing stops.
    // Without an independent directional guide, use net displacement
    // over the window instead of inventing a forward direction.
    const double taper=std::min({1.,(k+1)*h/std::max(w.window,.1),(M-k)*h/std::max(w.window,.1)});
    desired[k]=w.fraction*std::min(guide.directional?rl:step,vmax*h)*taper;
    prefix[k+1]=prefix[k]+signed_step[k];
    target_prefix[k+1]=target_prefix[k]+desired[k];
  }
  m.length_ratio=m.length_m/guide.length();
  // Compare interior control-point spacing with ordered reference spacing;
  // fixed endpoint triples and their adjacent transitions are tapered.
  const int count=std::max(1,n-5);
  for(int i=2;i<n-3;++i) {
    const Vec d={q[3*(i+1)]-q[3*i],q[3*(i+1)+1]-q[3*i+1],q[3*(i+1)+2]-q[3*i+2]};
    const double l=std::sqrt(dot(d,d)+eps*eps);
    const double taper=std::min({1.,(i-1)/2.,(n-3-i)/2.});
    const double a=std::clamp((i-1.)/spans,0.,1.),b=std::clamp(i/static_cast<double>(spans),0.,1.);
    const double ref=norm(sub(guide.at(b*guide.length()),guide.at(a*guide.length())));
    const double target=taper*std::min(ref,vmax*dt);
    const double error=l-target;
    m.distribution+=error*error/(count*cp_scale*cp_scale);
    if(g) for(int k=0;k<3;++k) {
      const double v=2*w.distribution*error*d[k]/(count*cp_scale*cp_scale*l);
      g[3*i+k]-=v;g[3*(i+1)+k]+=v;
    }
  }
  // Sliding windows over the entire curve. Prefix sums/difference array
  // keep both evaluation and gradient linear in sample count.
  const int W=static_cast<int>(std::clamp(std::ceil(w.window/h),1.,static_cast<double>(M)));
  const int windows=M-W+1;
  std::vector<double> gradient_prefix(M+1,0.);
  m.min_window_m=std::numeric_limits<double>::infinity();
  for(int a=0;a<windows;++a) {
    const int b=a+W;
    const Vec displacement=sub(samples[b].p,samples[a].p);
    const double magnitude=std::sqrt(dot(displacement,displacement)+eps*eps);
    const double progress=guide.directional?prefix[b]-prefix[a]:magnitude-eps;
    const double target=target_prefix[b]-target_prefix[a];
    const double den=std::max(W*scale,.05);
    const double error=std::max(0.,target-progress);
    m.min_window_m=std::min(m.min_window_m,progress);
    m.progress+=error*error/(windows*den*den);
    const double derivative=-2*w.progress*error/(windows*den*den);
    if(guide.directional) {
      gradient_prefix[a]+=derivative;gradient_prefix[b]-=derivative;
    } else {
      const Vec v=mul(displacement,derivative/magnitude);
      accumulate(g,samples[a],mul(v,-1.));accumulate(g,samples[b],v);
    }
  }
  double window_grad=0.;
  for(int k=0;k<M;++k) {
    window_grad+=gradient_prefix[k];
    const Vec v=add(edge_grad[k],mul(dir[k],window_grad));
    accumulate(g,samples[k],mul(v,-1.));
    accumulate(g,samples[k+1],v);
  }
  m.valid=std::isfinite(m.score(w))&&std::isfinite(m.defect(w));
  return m;
}
} // namespace quality
} // namespace ego_planner
