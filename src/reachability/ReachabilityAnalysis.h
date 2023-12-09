#pragma once

#include "fwd/crdcGeometry.h"
#include "fwd/creach.h"

namespace fub_reachability_based_planner::reachability {
struct ReachabilityAnalysis {
    ReachabilityAnalysis();
    ~ReachabilityAnalysis();
    ReachabilityAnalysis(ReachabilityAnalysis &&) noexcept;
    ReachabilityAnalysis & operator=(ReachabilityAnalysis &&) noexcept;

    std::unique_ptr<geometry::EigenPolyline> reference_path;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> coordinate_system;
    std::unique_ptr<reach::ReachableSet> reachable_set;
};
}  // namespace fub_reachability_based_planner::reachability
