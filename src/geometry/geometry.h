#pragma once
#include <map>
#include <memory>
#include <set>
#include <vector>
#include "reachability/fwd/creach.h"

/**
 * Contains computational geometry algorithms.
 */
namespace fub_reachability_based_planner::geometry {

/**
 * Retrieves the connected components from a set of reachable nodes.
 *
 * @param nodes a list of reachable nodes
 * @return a list of connected components. Each connected component is a list of the node indices it contains.
 */
std::vector<std::vector<int>> getConnectedComponents(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes);

/**
 * Determines the set of nodes each node overlaps with. Currently just a helper method for getConnectedComponents
 *
 * @param nodes a list of reachable nodes
 * @return a mapping from node index to the indices of the nodes it overlaps with.
 *         The domain of a node does not contain the node itself. No entry is contained
 *         in the map for a node that does not overlap with any other nodes.
 */
std::map<int, std::set<int>> getNodeOverlap(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes);

double getArea(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes);

}  // namespace fub_reachability_based_planner::geometry
