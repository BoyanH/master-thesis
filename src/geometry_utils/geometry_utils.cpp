#include "geometry_utils.h"
#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/connected_components.hpp>
#include <boost/polygon/polygon.hpp>
#include <numeric>
#include <reachset/data_structure/reach/reach_node.hpp>

namespace fub_reachability_based_planner::geometry_utils {
std::vector<reach::ReachNodeList> getConnectedComponents(const reach::ReachNodeList & nodes) {
    if (nodes.empty()) {
        return {};
    }

    // Get overlapping nodes. An overlap would be interpreted as an
    // edge in an undirected graph, from which we'll retrieve the connected components.
    auto overlap = getNodeOverlap(nodes);

    // Construct corresponding boost Graph from overlap
    using namespace boost;
    using Graph = adjacency_list<vecS, vecS, undirectedS>;
    using Vertex = graph_traits<Graph>::vertex_descriptor;

    Graph G(nodes.size());
    for (const auto & node_overlap : overlap) {
        auto node = node_overlap.first;
        auto neighbours = node_overlap.second;

        for (const auto & neighbor : neighbours) {
            add_edge(static_cast<Vertex>(node), static_cast<Vertex>(neighbor), G);
        }
    }

    // Extract the connected components of that graph
    std::vector<size_t> vertex_idx_to_component(num_vertices(G));
    size_t components_count = connected_components(
        G,
        make_iterator_property_map(vertex_idx_to_component.begin(), get(vertex_index, G), vertex_idx_to_component[0]));

    // And convert them to a nested list of nodes for convenience
    std::vector<reach::ReachNodeList> connected_components{components_count};
    for (auto i = vertex_idx_to_component.begin(); i != vertex_idx_to_component.end(); ++i) {
        auto vertex_idx = i - vertex_idx_to_component.begin();
        auto component_idx = *i;

        auto & component = connected_components.at(component_idx);
        auto & node = nodes.at(static_cast<size_t>(vertex_idx));

        component.emplace_back(node);
    }

    return connected_components;
}

std::map<size_t, std::set<size_t>> getNodeOverlap(const reach::ReachNodeList & nodes) {
    // See https://git.imp.fu-berlin.de/autoauto/commonroad-reach/-/blob/main/python_binding/pybind_utility.cpp#L18
    // Slightly adapted to our use-case

    // Node coordinates are floats, but we are treating them as ints for numerical stability
    // The precision defines how many places after the decimal point to consider
    double precision = std::pow(10.0, 2);

    // Convert reachable set nodes to boost rectangle and insert as a graph nodes into connectivity extractor
    boost::polygon::connectivity_extraction_90<int64_t> ce;
    for (const auto & node : nodes) {
        ce.insert(
            boost::polygon::rectangle_data<int64_t>(boost::numeric_cast<int64_t>(floor(node->p_lon_min() * precision)),
                                                    boost::numeric_cast<int64_t>(floor(node->p_lat_min() * precision)),
                                                    boost::numeric_cast<int64_t>(ceil(node->p_lon_max() * precision)),
                                                    boost::numeric_cast<int64_t>(ceil(node->p_lat_max() * precision))));
    }

    // Delegate functionality to boost
    std::map<size_t, std::set<size_t>> overlap;
    ce.extract(overlap);

    return overlap;
}

double getArea(const reach::ReachNodeList & nodes) {
    return std::accumulate(nodes.begin(), nodes.end(), 0.0, [](double sum, const auto & node) {
        return sum + (node->p_lon_max() - node->p_lon_min()) * (node->p_lat_max() - node->p_lat_min());
    });
}

double getLateralLength(const reach::ReachNodeList & nodes) {
    return std::accumulate(nodes.begin(), nodes.end(), 0.0,
                           [](double sum, const auto & node) { return sum + (node->p_lat_max() - node->p_lat_min()); });
}

driving_corridor::DrivableAreaAtStep computeDrivableArea(const reach::ReachAnalysis & analysis) {
    std::vector<double> drivable_area;

    for (auto & step : analysis) {
        double area = getArea(step.second);
        drivable_area.emplace_back(area);
    }

    return drivable_area;
}

driving_corridor::LateralLengthAtStep computeLateralLength(const driving_corridor::DrivingCorridor & corridor) {
    std::vector<double> drivable_length;

    for (auto & step : corridor) {
        double length = getLateralLength(step);
        drivable_length.emplace_back(length);
    }

    return drivable_length;
}

double getGeometryVectorNorm(const geometry_msgs::Vector3 & vector) {
    return std::sqrt(std::pow(vector.x, 2) + std::pow(vector.y, 2) + std::pow(vector.z, 2));
}

geometry_msgs::Vector3 getGeometryVectorsDiff(const geometry_msgs::Vector3 & a, const geometry_msgs::Vector3 & b) {
    geometry_msgs::Vector3 result;
    result.x = a.x - b.x;
    result.y = a.y - b.y;
    result.z = a.z - b.z;

    return result;
}

geometry_msgs::Vector3 getScaledGeometryVector(const geometry_msgs::Vector3 & vector, double scalar) {
    geometry_msgs::Vector3 result;

    result.x = vector.x * scalar;
    result.y = vector.y * scalar;
    result.z = vector.z * scalar;

    return result;
}
}  // namespace fub_reachability_based_planner::geometry_utils
