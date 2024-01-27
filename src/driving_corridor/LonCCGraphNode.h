#pragma once
#include "CCGraphNode.h"

namespace fub_reachability_based_planner::driving_corridor {
class LonCCGraphNode : public CCGraphNode {
   public:
    static std::shared_ptr<LonCCGraphNode> root(std::vector<std::shared_ptr<reach::ReachNode>>);
    explicit LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>>, Private);
    LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>>, const std::shared_ptr<CCGraphNode> &, Private);

   protected:
    double getCCWeight(const std::vector<std::shared_ptr<reach::ReachNode>> & component) override;
    Edge makeEdge(const std::vector<std::shared_ptr<reach::ReachNode>> & component, double weight) override;
};
}  // namespace fub_reachability_based_planner::driving_corridor
