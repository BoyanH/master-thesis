#include "geometry.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <boost/polygon/polygon.hpp>

namespace fub_reachability_based_planner::geometry {
std::map<int, std::set<int>> getNodeOverlap(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes) {
    // See https://git.imp.fu-berlin.de/autoauto/commonroad-reach/-/blob/main/python_binding/pybind_utility.cpp#L18
    // Slightly adapted to our use-case

    // Node coordinates are floats, but we are treating them as ints for numerical stability
    // The precision defines how many places after the decimal point to consider
    double precision = pow(10.0, 2);


    // Convert reachable set nodes to boost rectangle and insert as a graph nodes into connectivity extractor
    boost::polygon::connectivity_extraction_90<int64_t> ce;
    for (const auto &node : nodes) {
        ce.insert(boost::polygon::rectangle_data<int64_t>(
            boost::numeric_cast<int64_t>(floor(node->p_lon_min() * precision)),
            boost::numeric_cast<int64_t>(floor(node->p_lat_min() * precision)),
            boost::numeric_cast<int64_t>(ceil(node->p_lon_max() * precision)),
            boost::numeric_cast<int64_t>(ceil(node->p_lat_max() * precision))));
    }

    // Delegate functionality to boost
    std::map<int, std::set<int> > overlap;
    ce.extract(overlap);

    return overlap;
}
}
