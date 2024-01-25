#pragma once
#include <map>
#include <memory>
#include <set>
#include <vector>
#include "reachability/fwd/creach.h"

namespace fub_reachability_based_planner::geometry {
std::map<int, std::set<int>> getNodeOverlap(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes);
std::vector<std::vector<int>> getConnectedComponents(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes);
}  // namespace fub_reachability_based_planner::geometry
