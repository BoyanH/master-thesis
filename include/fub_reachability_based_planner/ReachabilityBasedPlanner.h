#pragma once

// TODO: Clean up includes here and in the implementation.
//       These are leftovers from the initial quick&dirty implementation.

// CommonRoad Drivability Checker:
// Definition of EigenPolyline, the type representing a reference path
#include <geometry/util.h>
// Curvilinear (Frenet) coordinate system
#include <geometry/curvilinear_coordinate_system.h>

#include <autonomos_atlas_lib/Position.h>
#include <autonomos_navigation_msgs/Route.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <fub_trajectory_planner/TrajectoryPlanner.h>
#include <visualization_msgs/MarkerArray.h>
#include <reachset/data_structure/reach/reach_set.hpp>

namespace fub_reachability_based_planner {

// Forward declarations
// TODO: Create headers for these?
namespace reachability {
class ReachabilityAnalyser;
class ReachabilityAnalysis;
class ReachabilityVisualiser;
}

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

    void initialize(ros::NodeHandle &node_handle, ros::NodeHandle &private_node_handle) override;

    bool check(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

    void update(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

    fub_trajectory_msgs::TrajectoryPtr plan(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

   private:
    /// pointer to dynamic reconfigure service
    boost::shared_ptr<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>> config_server_;

    /// dnyamic reconfigure callback
    void onNewConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig &config, uint32_t level);

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;

    /// pointers to algorithm implementations
    std::unique_ptr<reachability::ReachabilityAnalyser> reachability_analyser;

    /// pointers to algorithm results
    std::unique_ptr<reachability::ReachabilityAnalysis> reachability_analysis;

    /// pointers to visualization implementations
    std::shared_ptr<reachability::ReachabilityVisualiser> reachability_visualizer;
};
}  // namespace fub_reachability_based_planner
