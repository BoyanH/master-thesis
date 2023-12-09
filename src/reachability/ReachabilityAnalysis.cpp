#include "ReachabilityAnalysis.h"
#include <geometry/curvilinear_coordinate_system.h>
#include <reachset/data_structure/reach/reach_set.hpp>

namespace fub_reachability_based_planner::reachability {
// This boilerplate is all needed to allow for forward declarations in header.
// Destructor is needed to forward declare unique_ptr members.
// Move constructor is needed as the struct is used as a unique_ptr.
ReachabilityAnalysis::ReachabilityAnalysis() = default;
ReachabilityAnalysis::~ReachabilityAnalysis() = default;
ReachabilityAnalysis::ReachabilityAnalysis(ReachabilityAnalysis &&) noexcept = default;
ReachabilityAnalysis & ReachabilityAnalysis::operator=(ReachabilityAnalysis &&) noexcept = default;
}  // namespace fub_reachability_based_planner::reachability
