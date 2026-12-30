#undef NDEBUG
#include <cassert>
#include <ego_planner/inflation_escape.h>
using namespace ego_planner;
int main() {
  using P = Eigen::Vector3d;
  octomap::OcTree tree(0.1);
  for (int x=-2;x<15;++x)
    for (int y=-6;y<=6;++y)
      for (int z=-6;z<=6;++z) {
        auto cell = tree.updateNode(octomap::point3d(.1*x+.05,.1*y+.05,.1*z+.05),x<0);
        cell->setLogOdds(x<0 ? 3 : -3);
      }
  EscapeSpace space(tree,.25,.18);
  EscapeLimits config;
  auto bounds=[](const P &p){return p.z()<.4;};
  auto free=[](const P &p){return p.x()>=.2;};
  const P start(.195,0,0);
  auto exit=space.find(start,config,bounds,free);
  assert(exit && exit->x()>=.30 && exit->y()==0 && exit->z()==0);
  assert(!space.find(P(-.05,0,0),config,bounds,free));
  // 0.18 m body + 0.01 m padding - 0.10 m voxel = 0.09 m.
  assert(!space.find(P(.089,0,0),config,bounds,free));
  assert(space.find(P(.091,0,0),config,bounds,free));
  assert(space.find(P(.16,0,0),config,bounds,free));
  assert(!space.valid(P(.16,0,0),P(.12,0,0),bounds));
  assert(!space.valid(P(.3,.55,0),P(.3,.55,0),bounds)); // unknown 0.15 m away
  assert(!space.find(P(.195,.69,0),config,bounds,free));
  assert(!space.valid(*exit,start,bounds));
  assert(!space.valid(start,P(.5,0,.41),bounds));
  assert(!space.find(start,config,bounds,[](const P &){return false;}));
  // The starting footprint straddles the unknown map edge. Retreat
  // toward observed space only. Never accept a newly occupied contact.
  const P edge(1.05,.55,.05), inward(1.05,.25,.05);
  auto edge_mask=space.contacts(edge);
  assert(!space.valid(edge,inward,bounds));
  assert(space.valid(edge,inward,bounds,&edge_mask));
  assert(!space.valid(edge,P(1.05,.72,.05),bounds,&edge_mask));
  const P jitter(1.05,.551,.05);
  assert(!space.valid(jitter,inward,bounds,&edge_mask));
  assert(space.footprintClear(jitter,edge_mask));
  assert(space.valid(edge,inward,bounds,&edge_mask));
  assert(!space.footprintClear(P(1.05,.85,.05),edge_mask));
  tree.updateNode(octomap::point3d(1.05,.75,.05),true)->setLogOdds(3);
  assert(!space.valid(edge,inward,bounds,&edge_mask));
  tree.updateNode(octomap::point3d(.45,.05,.05),true)->setLogOdds(3);
  assert(!space.valid(start,*exit,bounds));
  assert(!space.valid(start,P(1.,0,0),bounds));
  // An isolated occupied start can be left, without erasing it or
  // treating new obstacles along the exit as part of the aircraft.
  const P trapped(.85,.05,.05);
  tree.updateNode(octomap::point3d(.85,.05,.05),true)->setLogOdds(3);
  auto mask=space.contacts(trapped);
  auto clear=[&](const P &p){return (p-trapped).norm()>.21;};
  assert(!space.find(trapped,config,bounds,clear));
  auto recovered=space.find(trapped,config,bounds,clear,&mask);
  assert(recovered && space.valid(trapped,*recovered,bounds,&mask));
  assert(!space.valid(trapped,trapped,bounds,&mask));
  assert(!space.valid(trapped,P(.45,.05,.05),bounds,&mask));
  const P obstacle=(trapped+*recovered)*.5;
  tree.updateNode(octomap::point3d(obstacle.x(),obstacle.y(),obstacle.z()),true)->setLogOdds(3);
  assert(!space.valid(trapped,*recovered,bounds,&mask));
  assert(!space.valid(trapped,P(.85,.65,.05),bounds,&mask));
  for (double d : {.1,.25,.5}) {
    const double dt = escapeKnot(d,config.speed,config.acceleration);
    assert(d/dt<=config.speed+1e-8 && d/(dt*dt)<=config.acceleration+1e-8);
  }
}
