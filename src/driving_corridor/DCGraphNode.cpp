#include "DCGraphNode.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::driving_corridor {

DCGraphNode::DCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes, Private) : _nodes(std::move(nodes)) {
    if (_nodes.empty()) {
        throw std::runtime_error("DCGraphNode expects a non-empty connected component of reachable nodes");
    }

    _step = _nodes.at(0)->step;
}

DCGraphNode::DCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes,
                         const std::shared_ptr<DCGraphNode> & parent, Private a_private)
    : DCGraphNode(std::move(nodes), a_private) {
    _parent = parent;
}

std::shared_ptr<DCGraphNode> DCGraphNode::root(std::vector<std::shared_ptr<reach::ReachNode>> nodes) {
    return std::make_shared<DCGraphNode>(std::move(nodes), Private());
}

std::vector<DCGraphNode::Edge> DCGraphNode::getOutgoingEdges() {
    using ReachNodesList = std::vector<std::shared_ptr<reach::ReachNode>>;

    ReachNodesList all_parents_nodes;
    for (auto & node : _nodes) {
        auto parent_nodes = node->vec_nodes_parent();
        all_parents_nodes.insert(all_parents_nodes.end(), parent_nodes.begin(), parent_nodes.end());
    }

    auto parent_connected_components = geometry::getConnectedComponents(all_parents_nodes);
    std::vector<DCGraphNode::Edge> edges;

    for (auto & component : parent_connected_components) {
        ReachNodesList nodes;
        for (int node_idx : component) {
            nodes.emplace_back(all_parents_nodes.at(static_cast<unsigned long>(node_idx)));
        }

        DCGraphNode::Edge edge;
        edge.target = std::make_shared<DCGraphNode>(DCGraphNode(nodes, shared_from_this(), Private()));
        edge.weight = 0;  // TODO

        edges.emplace_back(std::move(edge));
    }

    return edges;
}

std::shared_ptr<DCGraphNode> DCGraphNode::getParentNode() { return _parent; }

std::vector<std::shared_ptr<reach::ReachNode>> DCGraphNode::getReachableNodes() { return _nodes; }

bool DCGraphNode::isRoot() const { return !_parent; }

bool DCGraphNode::isLeaf() const { return _step == 0; }

}  // namespace fub_reachability_based_planner::driving_corridor
