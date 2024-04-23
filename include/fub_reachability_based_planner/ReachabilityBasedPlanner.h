#pragma once

#include <fub_reachability_based_planner/LateralPlan.h>
#include <fub_reachability_based_planner/LongitudinalPlan.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <fub_trajectory_planner/TrajectoryPlanner.h>
#include "fub_reachability_based_planner/LateralPlanResponse.h"
#include "fub_reachability_based_planner/LongitudinalPlanResponse.h"

namespace fub_reachability_based_planner {

// Forward declarations
namespace reachability {
class ReachabilityAnalyser;
class ReachabilityAnalysis;
class ReachabilityVisualiser;
}  // namespace reachability
namespace planning {
class LQOptimizationPlanner;
}  // namespace planning

/** ReachabilityBasedPlanner class. Contains the general functionality of this package.
 **
 ** @ingroup @@
 */
class ReachabilityBasedPlanner : public fub_trajectory_planner::TrajectoryPlanner {
   public:
    /** Constructor.
     */
    ReachabilityBasedPlanner();

    ReachabilityBasedPlanner(std::shared_ptr<reachability::ReachabilityVisualiser> reachability_visualizer_);

    /** Destructor.
     */
    virtual ~ReachabilityBasedPlanner();

    /** Sets the current dynamic configuration.
     **
     ** @param config
     */
    void setConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config);

    // TrajectoryPlanner interface

    void initialize(ros::NodeHandle & node_handle, ros::NodeHandle & private_node_handle) override;

    bool check(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

    void update(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

    fub_trajectory_msgs::TrajectoryPtr plan(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

   private:
    /**
     * Uses the reachability analysis to extract driving corridors
     * and use these as constraints to a convex optimization problem.
     * 1. Extract longitudinal driving corridor
     * 2. Plan longitudinally
     * 3. Extract lateral driving corridor
     * 4. Plan laterally
     *
     * Then uses the planning parameters to create
     * a trajectory based on the longitudinal and lateral plan.
     *
     * Assigns the extracted corridors to the reachability analysis, so they can be visualized.
     */
    fub_trajectory_msgs::TrajectoryPtr planViaReachabilityAnalysis(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        reachability::ReachabilityAnalysis & analysis);

    static fub_trajectory_msgs::TrajectoryPtr createTrajectory(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const reachability::ReachabilityAnalysis & analysis, const LongitudinalPlan & lon_plan,
        const LateralPlan & lat_plan);

    /**
     * Computes velocity based on traveled distance along a circular segment.
     *
     * Adapted from fub_trajectory_tools/Kinematics, as there were issues in the implementation,
     * such as the yaw rate being set as angular.x and the velocity being only set as linear.x.
     */
    static geometry_msgs::Twist getVelocity(const geometry_msgs::Pose & previous, const geometry_msgs::Pose & current,
                                            const ros::Duration & time_diff, double wheelbase_length);

    /**
     * Computes the difference between two given twists, which is used to
     * determine the acceleration based on change of velocity.
     *
     * Adapted from fub_trajectory_tools/Kinematics for consistency with getVelocity.
     */
    static geometry_msgs::Twist getTwistDifference(const geometry_msgs::Twist & previous,
                                                   const geometry_msgs::Twist & current);

    /**
     * Publishes a planning step containing the starting odometry,
     * the resulting trajectory, as well as the longitudinal and lateral
     * planning problems and solutions.
     * The data is needed for the computation of evaluation metrics and plots.
     */
    void publishPlanningStep(const nav_msgs::Odometry & odometry, const reachability::ReachabilityAnalysis & analysis,
                             const fub_trajectory_msgs::Trajectory & trajectory,
                             const LongitudinalPlan & longitudinal_plan, const LateralPlan & lateral_plan);

    /**
     * Publishes a planning step for which path planning failed.
     */
    void publishPlanningStep(const nav_msgs::Odometry & odometry);

    /// pointer to dynamic reconfigure service
    boost::shared_ptr<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>>
        config_server_;

    /// dnyamic reconfigure callback
    void onNewConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config, uint32_t level);

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;

    /// pointers to algorithm implementations
    std::unique_ptr<reachability::ReachabilityAnalyser> reachability_analyser;
    std::unique_ptr<planning::LQOptimizationPlanner> planner;

    /// pointers to visualization implementations
    std::shared_ptr<reachability::ReachabilityVisualiser> reachability_visualizer;

    /// publisher for /analytics/planning_step used for evaluation
    ros::Publisher pub_planning_step_;
};
}  // namespace fub_reachability_based_planner
