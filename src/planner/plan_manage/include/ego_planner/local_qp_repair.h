#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <vector>

namespace ego_planner {
// Euclidean projection (convex QP) onto sparse linear slabs using Dykstra's
// algorithm. First/last three values are constants, not solver variables.
// Failure to converge is not a certificate of infeasibility.
inline bool repairAxis(std::vector<double>& q, double dt, double v, double a,
                       int iterations, std::chrono::steady_clock::time_point deadline)
{
  const int n = static_cast<int>(q.size());
  if (n < 7 || !std::isfinite(dt) || dt <= 0 || !std::isfinite(v) || v <= 0 ||
      !std::isfinite(a) || a <= 0 || iterations <= 0 ||
      !std::all_of(q.begin(), q.end(), [](double x){return std::isfinite(x);}))
    return false;
  struct Row { int i, count; std::array<double,3> c; double limit, norm2, correction=0; };
  std::vector<Row> rows;
  const auto free = [n](int i){return i>=3 && i<n-3;};
  for (int count : {2,3})
    for (int i=0; i+count<=n; ++i) {
      Row r{i,count,count==2?std::array<double,3>{-1,1,0}:std::array<double,3>{1,-2,1},
            count==2?v*dt:a*dt*dt,0};
      double value=0;
      for(int j=0;j<count;++j) {
        value+=r.c[j]*q[i+j];
        if(free(i+j)) r.norm2+=r.c[j]*r.c[j];
      }
      if(r.norm2==0) {if(std::abs(value)>r.limit+1e-10) return false;}
      else rows.push_back(r);
    }
  for(int sweep=0;sweep<iterations;++sweep) {
    if(std::chrono::steady_clock::now()>=deadline) return false;
    double change=0;
    for(auto& r:rows) {
      double value=0;
      for(int j=0;j<r.count;++j) value+=r.c[j]*q[r.i+j];
      value+=r.correction*r.norm2;
      const double next=(value-std::clamp(value,-r.limit,r.limit))/r.norm2;
      const double delta=r.correction-next;
      for(int j=0;j<r.count;++j) if(free(r.i+j)) q[r.i+j]+=delta*r.c[j];
      change=std::max(change,std::abs(delta));
      r.correction=next;
    }
    if(change<1e-9) {
      bool feasible=true;
      for(const auto& r:rows) {
        double value=0;
        for(int j=0;j<r.count;++j) value+=r.c[j]*q[r.i+j];
        if(!std::isfinite(value)||std::abs(value)>r.limit+1e-8) {feasible=false;break;}
      }
      if(feasible) return true;
    }
  }
  return false;
}
}
