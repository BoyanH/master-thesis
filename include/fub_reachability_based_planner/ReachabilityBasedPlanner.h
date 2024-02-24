#pragma once

#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <fub_trajectory_planner/TrajectoryPlanner.h>
#include "planning/LQOptimizationPlanner.h"

namespace fub_reachability_based_planner {

// Forward declarations
namespace reachability {
class ReachabilityAnalyser;
class ReachabilityAnalysis;
class ReachabilityVisualiser;
}  // namespace reachability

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
    fub_trajectory_msgs::TrajectoryPtr createTrajectory(const reachability::ReachabilityAnalysis & analysis,
                                                        const LongitudinalPlanResponse & lon_plan,
                                                        const LateralPlanResponse & lat_plan);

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

    /// pointers to algorithm results
    std::shared_ptr<reachability::ReachabilityAnalysis> reachability_analysis;

    /// pointers to visualization implementations
    std::shared_ptr<reachability::ReachabilityVisualiser> reachability_visualizer;
};
}  // namespace fub_reachability_based_planner
