#pragma once

namespace fub_reachability_based_planner {

class ReachabilityBasedPlannerConfig;

namespace reachability {
// forward declarations
struct ReachabilityAnalysis;

class ReachabilityVisualiser {
   public:
    virtual ~ReachabilityVisualiser() = default;

    virtual void visualise(const ReachabilityAnalysis & analysis) = 0;

    virtual void clear() = 0;

    /** Sets the current dynamic configuration.
     **
     ** @param config
     */
    virtual void setConfig(ReachabilityBasedPlannerConfig & config) = 0;
};
}  // namespace reachability
}  // namespace fub_reachability_based_planner
