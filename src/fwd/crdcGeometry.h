#pragma once

#include <vector>
#include <memory>
#include <Eigen/Dense>

/**
 * Forward declarations for CommonRoad Drivability Checker's geometry module.
 */

namespace geometry {
class CurvilinearCoordinateSystem;
using EigenPolyline = std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>>;
}  // namespace geometry

namespace reach {
using Polyline = geometry::EigenPolyline;
}
