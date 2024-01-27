#include "geometry.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <boost/polygon/polygon.hpp>
#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/connected_components.hpp>

namespace fub_reachability_based_planner::geometry {
std::vector<std::vector<int>> getConnectedComponents(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes) {
    // Get overlapping nodes. An overlap would be interpreted as an
    // edge in an undirected graph, from which we'll retrieve the connected components.
    auto overlap = getNodeOverlap(nodes);

    // Construct corresponding boost Graph from overlap
    using namespace boost;
    using Graph = adjacency_list < vecS, vecS, undirectedS >;
    using Vertex = graph_traits < Graph >::vertex_descriptor;

    Graph G(nodes.size());
    for (const auto & node_overlap : overlap) {
        auto node = node_overlap.first;
        auto neighbours = node_overlap.second;

        for (const auto & neighbor : neighbours) {
            add_edge(static_cast<Vertex>(node), static_cast<Vertex>(neighbor), G);
        }
    }

    // Extract the connected components of that graph
    std::vector<int> vertex_idx_to_component(num_vertices(G));
    int components_count = connected_components
        (G, make_iterator_property_map(vertex_idx_to_component.begin(), get(vertex_index, G), vertex_idx_to_component[0]));

    // Convert components to the desired output format
    std::vector<std::vector<int>> components{static_cast<unsigned long>(components_count)};
    for (auto i = vertex_idx_to_component.begin(); i != vertex_idx_to_component.end(); ++i) {
        auto vertex_idx = i - vertex_idx_to_component.begin();
        auto component_idx = *i;

        components.at(static_cast<unsigned long>(component_idx)).emplace_back(vertex_idx);
    }

    return components;
}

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

double getArea(const std::vector<std::shared_ptr<reach::ReachNode>> & nodes) {
    double area = 0;

    for (auto & node : nodes) {
        area += (node->p_lon_max() - node->p_lon_min()) * (node->p_lat_max() - node->p_lat_min());
    }

    return area;
}
}
