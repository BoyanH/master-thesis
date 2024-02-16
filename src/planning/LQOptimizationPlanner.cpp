#include "LQOptimizationPlanner.h"
#include "fub_reachability_based_planner/LongitudinalPlan.h"

namespace fub_reachability_based_planner::planning {
LQOptimizationPlanner::LongitudinalPlan LQOptimizationPlanner::planLongitudinally(
    const reachability::ReachabilityAnalysis &) {
    if (!longitudinal_planner_client) {
        throw std::runtime_error(
            "LQOptimizationPlanner is not initialized! Did you forget to call its initialize method?");
    }

    fub_reachability_based_planner::LongitudinalPlan longitudinal_plan;

    // TODO: set parameters...

    longitudinal_planner_client->call(longitudinal_plan);
    return {};
}
void LQOptimizationPlanner::initialize(ros::NodeHandle & node_handle, ros::NodeHandle & /*private_node_handle */) {
    // TODO: nasty name clash
    ros::ServiceClient python_planner_client = node_handle.serviceClient<fub_reachability_based_planner::LongitudinalPlan>("/path_plan/longitudinal");
    longitudinal_planner_client = std::make_unique<ros::ServiceClient>(std::move(python_planner_client));
}
}  // namespace fub_reachability_based_planner::planning
