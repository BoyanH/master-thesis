#pragma once
#include "fwd/creach.h"
#include "reachability/ReachabilityAnalysis.h"
#include "ros/node_handle.h"
#include "ros/service_client.h"
#include "fub_reachability_based_planner/LongitudinalPlan.h"

namespace fub_reachability_based_planner::planning {
/**
 * TODO
 */
class LQOptimizationPlanner {
   public:
    void initialize(ros::NodeHandle & node_handle, ros::NodeHandle & private_node_handle);

    LongitudinalPlan::Response planLongitudinally(const reachability::ReachabilityAnalysis & analysis);

   private:
    std::unique_ptr<ros::ServiceClient> longitudinal_planner_client;

    static double getMinReachNodeValueByKey(reach::ReachNodeList nodes, const std::function<double(const reach::ReachNodePtr &)> & key);

    static double getMaxReachNodeValueByKey(reach::ReachNodeList nodes, const std::function<double(const reach::ReachNodePtr &)> & key);
};
}  // namespace fub_reachability_based_planner::planning
