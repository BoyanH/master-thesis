#pragma once

#include <ros/time.h>
#include "driving_corridor/types.h"
#include "fwd/crdcGeometry.h"
#include "fwd/creach.h"

namespace fub_reachability_based_planner::reachability {
struct ReachabilityAnalysis {
    ReachabilityAnalysis();
    ~ReachabilityAnalysis();
    ReachabilityAnalysis(ReachabilityAnalysis &&) noexcept;
    ReachabilityAnalysis & operator=(ReachabilityAnalysis &&) noexcept;

    reach::ConfigurationPtr reach_config;
    std::shared_ptr<geometry::EigenPolyline> reference_path;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> coordinate_system;
    std::unique_ptr<reach::ReachableSet> reachable_set;

    std::unique_ptr<driving_corridor::DrivingCorridor> lon_corridor;
    std::unique_ptr<driving_corridor::DrivingCorridor> lat_corridor;

    // Measuring performance
    uint64_t start_stamp;
    uint64_t end_stamp;
};
}  // namespace fub_reachability_based_planner::reachability
