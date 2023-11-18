#pragma once

#include <collision/collision_checker.h>
#include <reachset/data_structure/configuration.hpp>
#include <reachset/data_structure/reach/reach_set.hpp>

namespace fub_reachability_based_planner::reachability {
struct ReachabilityAnalysis {
    std::unique_ptr<geometry::EigenPolyline> reference_path;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> coordinate_system;
    std::unique_ptr<reach::ReachableSet> reachable_set;
};
}  // namespace fub_reachability_based_planner::reachability
