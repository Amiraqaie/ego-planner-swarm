#pragma once
#include <octomap/OcTree.h>
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace ngd_depth {
// Kept self-contained in EGO and Trav so either repository builds independently.
// Import only the selected cells. Preserve pruned leaves as single nodes and
// rebase keys so the selected depth is the working tree's finest resolution.
class WorkingTree final : public octomap::OcTree {
  using Node = octomap::OcTreeNode;
  static bool completeFree(const octomap::OcTree& src, const Node* n, double threshold) {
    if (!src.nodeHasChildren(n)) return n->getOccupancy() <= threshold;
    for (unsigned i=0; i<8; ++i)
      if (!src.nodeChildExists(n,i) || !completeFree(src,src.getNodeChild(n,i),threshold))
        return false;
    return true;
  }
public:
  WorkingTree(const octomap::OcTree& src, unsigned depth, double threshold)
    : octomap::OcTree(src.getNodeSize(depth)) {
    const unsigned shift=src.getTreeDepth()-depth;
    for (auto it=src.begin_leafs(depth); it!=src.end_leafs(); ++it) {
      // Inner occupancy is the maximum child log odds. Missing children
      // prohibit free space but never mask a known occupied descendant.
      if (!src.isNodeOccupied(*it) && !completeFree(src,&*it,threshold)) continue;
      if (it.getDepth()==0) throw std::invalid_argument("Unsupported root-only map");
      auto key=it.getKey();
      for (unsigned axis=0; axis<3; ++axis)
        key[axis]=(key[axis]>>shift)+32768u-(32768u>>shift);
      if (!root) {root=new Node(); tree_size=1; size_changed=true;}
      Node* n=root;
      for (unsigned i=0; i<it.getDepth()+shift; ++i) {
        const auto child=octomap::computeChildIdx(key,15-i);
        n=nodeChildExists(n,child)?getNodeChild(n,child):createNodeChild(n,child);
      }
      n->setLogOdds(it->getLogOdds());
    }
    updateInnerOccupancy();
  }
};

inline void select(std::unique_ptr<octomap::AbstractOcTree>& map, int depth,
                   double threshold, double expected=0.) {
  auto* tree=dynamic_cast<octomap::OcTree*>(map.get());
  if (!tree || depth<1 || depth>16 || tree->getTreeDepth()!=16)
    throw std::invalid_argument("Expected a full OcTree and read depth 1..16");
  const double r=tree->getNodeSize(depth);
  if (!std::isfinite(r) || r<=0 || (expected>0 && std::abs(r-expected)>1e-8))
    throw std::invalid_argument("OctoMap read depth conflicts with configured resolution");
  if (depth!=16) map.reset(new WorkingTree(*tree,depth,threshold));
}
} // namespace ngd_depth
