#pragma once
#include <functional>
#include "CCGraphNode.h"
#include "types.h"

namespace fub_reachability_based_planner::driving_corridor {
class LatCCGraphNode : public CCGraphNode {
   public:
    /**
     * The longitudinal background information for this
     * lateral connected components graph.
     * That's the corridor, it's lateral length, and
     * the planned longitudinal positions from it.
     */
    struct LonBackground {
        /**
         * The corresponding longitudinal driving corridor.
         */
        DrivingCorridorPtr corridor;

        /**
         * The longitudinal positions at each discrete time step,
         * as retrieved by the longitudinal planner.
         * Needed to filter reachable sets to the ones "matching"
         * the longitudinal plan.
         */
        LongitudinalPlanPtr positions_at_step;

        /**
         * The total length available laterally in each discrete
         * time step of the given longitudinal driving corridor.
         * Needed to compute the *lateral length lost* metric
         * used for the shortest path algorithm.
         * See `getCCWeight` implementation.
         */
        LateralLengthAtStepPtr lat_length_at_step;
    };

    /**
     * Factory method for creating root nodes in the LatCCGraph.
     * The outgoing edges of this root will lead to the connected components in the final step.
     * See CCGraphNode::Private for further technical details.
     */
    static std::shared_ptr<LatCCGraphNode> root(const reach::ReachNodeList&, std::shared_ptr<LonBackground> lon_background);
    LatCCGraphNode(reach::ReachNodeList, std::shared_ptr<LonBackground> lon_background, Private);
    LatCCGraphNode(reach::ReachNodeList, CCGraphNodePtr, std::shared_ptr<LonBackground> lon_background, Private);

   protected:
    double getCCWeight(const reach::ReachNodeList & component) override;
    Edge makeEdge(reach::ReachNodeList component, double weight) override;
    reach::ReachNodeList getPredecessorReachNodes() override;

   private:
    static std::function<bool(const reach::ReachNodePtr &)> getIsInLongitudinalPlanFunctor(
        const LongitudinalPlan & plan, size_t step);
    static bool isInLongitudinalPlan(const reach::ReachNodePtr & node, double longitudinal_position_at_step, double epsilon);

    std::shared_ptr<LonBackground> _lon_background;
};
}  // namespace fub_reachability_based_planner::driving_corridor
