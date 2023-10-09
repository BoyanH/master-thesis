#pragma once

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

/** ReachabilityBasedPlanner class. Contains the general functionality of this package.
 **
 ** @ingroup @@
 */
class ReachabilityBasedPlanner : public fub_trajectory_planner::TrajectoryPlanner {
   public:
    /** Constructor.
     */
    ReachabilityBasedPlanner();

    /** Destructor.
     */
    virtual ~ReachabilityBasedPlanner();

    /** Sets the current dynamic configuration.
     **
     ** @param config
     */
    void setConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config);

    // TrajectoryPlanner interface

    bool check(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

    void update(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

    fub_trajectory_msgs::TrajectoryPtr plan(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) override;

    std::shared_ptr<visualization_msgs::MarkerArray> getLastReferencePathVisualization();

    // store the last reachable set interface for later visualization
    std::shared_ptr<reach::ReachableSet> last_reach_set_;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> _last_coordinate_system;

   private:

    // TODO: consider using pImpl idiom or splitting in further classes

    std::shared_ptr<geometry::CurvilinearCoordinateSystem> createCoordinateSystem(std::shared_ptr<geometry::EigenPolyline>);

    /**
     * @return a reference path for the planning problem as expected by CommonRoad Reach
     */
    std::shared_ptr<geometry::EigenPolyline> computeReferencePath(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters);

    /**
     * @return the closest lane to the start position in the planning problem
     * in the same road section as the first segment of the global route.
     */
    autonomos::atlas::ConstLanePtr getInitialLane(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters);

    // stores the last computed reference path for later visualization
    std::shared_ptr<geometry::EigenPolyline> last_reference_path_;

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;
};
}  // namespace fub_reachability_based_planner
