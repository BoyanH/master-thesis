#pragma once
#include "reachability/ReachabilityAnalysis.h"
#include "ros/node_handle.h"
#include "ros/service_client.h"

namespace fub_reachability_based_planner::planning {
/**
 * TODO
 */
class LQOptimizationPlanner {
   public:
    // TODO: duplicate declaration here and in geometry/types.h; See where it's best to be defined.
    using LongitudinalPlan = std::vector<double>;

    void initialize(ros::NodeHandle & node_handle, ros::NodeHandle & private_node_handle);

    LongitudinalPlan planLongitudinally(const reachability::ReachabilityAnalysis & analysis);

   private:
    std::unique_ptr<ros::ServiceClient> longitudinal_planner_client;
};
}  // namespace fub_reachability_based_planner::planning
