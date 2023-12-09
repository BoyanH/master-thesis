#pragma once

#include <Eigen/Dense>

/**
 * Forward declarations for main CommonRoad-Reach classes.
 */

namespace reach {
class ReachNode;
class ReachableSet;
typedef std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>> Polyline;
}  // namespace reach
