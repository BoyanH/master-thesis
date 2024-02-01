#pragma once
#include "CCGraphNode.h"

namespace fub_reachability_based_planner::driving_corridor {
class LonCCGraphNode : public CCGraphNode {
   public:
    static std::shared_ptr<LonCCGraphNode> root(reach::ReachNodeList, const std::shared_ptr<std::vector<double>> &);
    explicit LonCCGraphNode(reach::ReachNodeList, std::shared_ptr<std::vector<double>>, Private);
    LonCCGraphNode(reach::ReachNodeList, const CCGraphNodePtr &,
                   std::shared_ptr<std::vector<double>> total_drivable_area_at_step, Private);

   protected:
    double getCCWeight(const reach::ReachNodeList & component) override;
    Edge makeEdge(const reach::ReachNodeList & component, double weight) override;

   private:
    std::shared_ptr<std::vector<double>> _total_drivable_area_at_step;
};
}  // namespace fub_reachability_based_planner::driving_corridor
