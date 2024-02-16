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
    ~NullReachabilityVisualiser() override = default;

    void visualize(std::shared_ptr<ReachabilityAnalysis> /* analysis */) override {
        // Do nothing.
    }

    void clear() override {
        // Do nothing.
    }
};
}  // namespace fub_reachability_based_planner::reachability
