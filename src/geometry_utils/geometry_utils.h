#pragma once
#include <geometry_msgs/Twist.h>
#include <map>
#include <memory>
#include <set>
#include <vector>
#include "driving_corridor/types.h"
#include "fwd/creach.h"

/**
 * Contains computational geometry algorithms.
 */
namespace fub_reachability_based_planner::geometry_utils {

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

double getArea(const reach::ReachNodeList & nodes);

double getLateralLength(const reach::ReachNodeList & nodes);

/**
 * @return a vector with the i. element being the drivable area at the i. discrete time step
 */
driving_corridor::DrivableAreaAtStep computeDrivableArea(const reach::ReachAnalysis & analysis);

/**
 * @return a vector with the i. element being the drivable length available in the given
 * longitudinal driving corridor at the i. discrete time step
 */
driving_corridor::LateralLengthAtStep computeLateralLength(const driving_corridor::DrivingCorridor & corridor);

/**
 * @return the norm of the given vector
 */
double getGeometryVectorNorm(const geometry_msgs::Vector3 & vector);

/**
 * @return the vector difference a-b
 */
geometry_msgs::Vector3 getGeometryVectorsDiff(const geometry_msgs::Vector3 & a, const geometry_msgs::Vector3 & b);

/**
 * @return the given vector scaled by the given scalar
 */
geometry_msgs::Vector3 getScaledGeometryVector(const geometry_msgs::Vector3 & vector, double scalar);

}  // namespace fub_reachability_based_planner::geometry_utils
