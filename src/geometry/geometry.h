#pragma once
#include <map>
#include <memory>
#include <set>
#include <vector>
#include "fwd/creach.h"

/**
 * Contains computational geometry algorithms.
 */
namespace fub_reachability_based_planner::geometry {

/**
 * Retrieves the connected components from a set of reachable nodes.
 *
 * @param nodes a list of reachable nodes
 * @return a list of connected components.
 */
std::vector<reach::ReachNodeList> getConnectedComponents(const reach::ReachNodeList & nodes);

/**
 * Determines the set of nodes each node overlaps with. Currently just a helper method for getConnectedComponents
 *
 * @param nodes a list of reachable nodes
 * @return a mapping from node index to the indices of the nodes it overlaps with.
 *         The domain of a node does not contain the node itself. No entry is contained
 *         in the map for a node that does not overlap with any other nodes.
 */
std::map<size_t, std::set<size_t>> getNodeOverlap(const reach::ReachNodeList & nodes);

double getArea(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes);

double getLateralLength(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes);

}  // namespace fub_reachability_based_planner::geometry
