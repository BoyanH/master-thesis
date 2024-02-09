#pragma once
#include "CCGraphNode.h"

namespace fub_reachability_based_planner::driving_corridor {
class LonCCGraphNode : public CCGraphNode {
   public:
    /**
     * Factory method for creating root nodes in the LonCCGraph.
     * The outgoing edges of this root will lead to the connected components in the final step.
     * See CCGraphNode::Private for further technical details.
     */
    static std::shared_ptr<LonCCGraphNode> root(const reach::ReachNodeList&,
                                                std::shared_ptr<std::vector<double>> total_drivable_area_at_step);
    LonCCGraphNode(reach::ReachNodeList, std::shared_ptr<std::vector<double>> total_drivable_area_at_step, Private);
    LonCCGraphNode(reach::ReachNodeList, CCGraphNodePtr,
                   std::shared_ptr<std::vector<double>> total_drivable_area_at_step, Private);

   protected:
    double getCCWeight(const reach::ReachNodeList & component) override;
    Edge makeEdge(reach::ReachNodeList component, double weight) override;

   private:
    /**
     * The total drivable area available in each discrete time step.
     * Needed to compute the *drivable area lost* metric
     * used for the shortest path algorithm.
     * See `getCCWeight` implementation.
     */
    std::shared_ptr<std::vector<double>> _total_drivable_area_at_step;
};
}  // namespace fub_reachability_based_planner::driving_corridor
