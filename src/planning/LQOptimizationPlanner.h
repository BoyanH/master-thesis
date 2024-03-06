#pragma once
#include <autonomos_navigation_msgs/RouteSegment.h>
#include "fub_reachability_based_planner/LateralPlan.h"
#include "fub_reachability_based_planner/LongitudinalPlan.h"
#include "fwd/creach.h"
#include "reachability/ReachabilityAnalysis.h"
#include "ros/node_handle.h"
#include "ros/service_client.h"

// forward declarations
namespace autonomos::atlas {
class Atlas;
class Position;
namespace annotation {
class Annotations;
}
}  // namespace autonomos::atlas
namespace fub_trajectory_planner {
struct TrajectoryPlannerParameters;
class TrajectoryPlannerConfig;
}  // namespace fub_trajectory_planner
namespace fub_reachability_based_planner {
class ReachabilityBasedPlannerConfig;
}  // namespace fub_reachability_based_planner

namespace fub_reachability_based_planner::planning {
/**
 * TODO
 */
class LQOptimizationPlanner {
   public:
    void initialize(ros::NodeHandle & node_handle, ros::NodeHandle & private_node_handle);

    LongitudinalPlan::Response planLongitudinally(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
        const fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config,
        const reachability::ReachabilityAnalysis & analysis);

    LateralPlan::Response planLaterally(const LongitudinalPlanResponse & longitudinal_plan,
                                        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
                                        const fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config,
                                        const reachability::ReachabilityAnalysis & analysis);

   private:
    std::unique_ptr<ros::ServiceClient> longitudinal_planner_client;
    std::unique_ptr<ros::ServiceClient> lateral_planner_client;

    /**
     * Currently a constant speed limit is used for the entire plan.
     * @return the minimum allowed speed in the entire route, in m/s
     */
    static double determineReferenceVelocity(
        const std::vector<autonomos_navigation_msgs::RouteSegment> & segments,
        const std::shared_ptr<autonomos::atlas::Atlas const> & map,
        const std::shared_ptr<autonomos::atlas::annotation::Annotations> & annotations);

    static double getMinReachNodeValueByKey(reach::ReachNodeList nodes,
                                            const std::function<double(const reach::ReachNodePtr &)> & key);

    static double getMaxReachNodeValueByKey(reach::ReachNodeList nodes,
                                            const std::function<double(const reach::ReachNodePtr &)> & key);
};
}  // namespace fub_reachability_based_planner::planning
