#pragma once

namespace fub_reachability_based_planner {

class ReachabilityVisualizerConfig;

namespace reachability {
// forward declarations
struct ReachabilityAnalysis;

class ReachabilityVisualiser {
   public:
    virtual ~ReachabilityVisualiser() = default;

    virtual void visualize(std::shared_ptr<ReachabilityAnalysis> analysis) = 0;

    virtual void clear() = 0;
};
}  // namespace reachability
}  // namespace fub_reachability_based_planner
