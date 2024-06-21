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
 * Delegates the optimization problem to the python node in scripts/path_planner.py,
 * which in term uses python planners defined in fub_reachability_based_planner/planning.
 * Extracts all the needed constraints from the corresponding driving corridor, expected
 * to be contained in the the given reachability analysis, as well as from the configuration
 * and planning parameters.
 */
class LQOptimizationPlanner {
   public:
    void initialize(ros::NodeHandle & node_handle, ros::NodeHandle & private_node_handle);

    /**
     * Computes the parameters for the longitudinal planning optimization problem
     * and delegates solving to the corresponding ROS service, i.e. python implementation.
     *
     * Planning (optimizing) for 90% of the allowed velocity, based on reference path curvature,
     * configuration and speed limit. We call this the reference velocity.
     * Using the same values from the reachability analysis
     * as hard velocity constraints. With conservative enough speed limits and accelerations
     * used to compute the reference velocity, there should be enough room for a
     * feasible lateral plan.
     */
    LongitudinalPlan planLongitudinally(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
                                        const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
                                        const fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config,
                                        const reachability::ReachabilityAnalysis & analysis);

    /**
     * Computes the parameters for the lateral planning optimization problem
     * and delegates solving to the corresponding ROS service, i.e. python implementation.
     * Currently using the same lateral acceleration constraints that were used to determine
     * the reference velocity in the longitudinal plan. If this ever leads to infeasible
     * plans, consider using more conservative values longitudinally and less so laterally.
     */
    LateralPlan planLaterally(const LongitudinalPlanResponsePayload & longitudinal_plan,
                              const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
                              const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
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
