#undef NDEBUG
#include <cassert>
#include <ego_planner/local_qp_repair.h>
using namespace ego_planner;
int main() {
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(1);
  std::vector<double> q{0,0,0,.15,.55,.75,.75,.75};
  assert(repairAxis(q,1.,.3,3.,2000,deadline));
  assert(std::abs(q[3]-.2)<1e-7 && std::abs(q[4]-.5)<1e-7);
  assert(q[0]==0 && q[2]==0 && q[5]==.75 && q[7]==.75);
  std::vector<double> bad{0,0,.5,.6,.7,.8,.8,.8};
  assert(!repairAxis(bad,1.,.3,3.,2000,deadline));
  std::vector<double> short_path{0,0,0,0,4,4,4};
  assert(!repairAxis(short_path,1.,.3,3.,200,deadline));
  assert(!repairAxis(q,0.,.3,3.,2000,deadline));
}
