#pragma once

#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>

namespace fub_reachability_based_planner {

/** ReachabilityBasedPlanner class. Contains the general functionality of this package.
 **
 ** @ingroup @@
 */
class ReachabilityBasedPlanner {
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

   private:
    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;
};
}
