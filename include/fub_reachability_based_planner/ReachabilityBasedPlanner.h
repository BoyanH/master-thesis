#pragma once

#include <autonomos_navigation_msgs/Route.h>
#include <fub_trajectory_planner/TrajectoryPlanner.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>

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

   private:
    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;
};
}
