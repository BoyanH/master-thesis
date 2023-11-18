#pragma once

#include "ReachabilityVisualiser.h"

namespace fub_reachability_based_planner::reachability {

/**
 * Null object pattern implementation of a ReachabilityVisualiser.
 * Allows client code not to care whether we have a visualiser or not,
 * it just calls it whenever necessary.
 */
class NullReachabilityVisualiser : public ReachabilityVisualiser {
   public:
    ~NullReachabilityVisualiser() = default;

    void visualise(const ReachabilityAnalysis & /* analysis */) {
        // Do nothing.
    }

    virtual void clear() {
        // Do nothing.
    }

    virtual void setConfig(ReachabilityBasedPlannerConfig & /* config */) {
        // Do nothing.
    }
};
}  // namespace fub_reachability_based_planner::reachability
