#include "CCGraphNode.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::driving_corridor {

CCGraphNode::CCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes, Private) : _nodes(std::move(nodes)) {
    if (_nodes.empty()) {
        throw std::runtime_error("DCGraphNode expects a non-empty connected component of reachable nodes");
    }

    _step = _nodes.at(0)->step;
}

CCGraphNode::CCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes,
                         const std::shared_ptr<CCGraphNode> & parent, Private a_private)
    : CCGraphNode(std::move(nodes), a_private) {
    _parent = parent;
}

std::shared_ptr<CCGraphNode> CCGraphNode::root(std::vector<std::shared_ptr<reach::ReachNode>> nodes) {
    return std::make_shared<CCGraphNode>(std::move(nodes), Private());
}

std::vector<CCGraphNode::Edge> CCGraphNode::getOutgoingEdges() {
    using ReachNodesList = std::vector<std::shared_ptr<reach::ReachNode>>;

    ReachNodesList all_parents_nodes;
    for (auto & node : _nodes) {
        auto parent_nodes = node->vec_nodes_parent();
        all_parents_nodes.insert(all_parents_nodes.end(), parent_nodes.begin(), parent_nodes.end());
    }

    auto parent_connected_components = geometry::getConnectedComponents(all_parents_nodes);
    std::vector<CCGraphNode::Edge> edges;

    for (auto & component : parent_connected_components) {
        ReachNodesList nodes;
        for (int node_idx : component) {
            nodes.emplace_back(all_parents_nodes.at(static_cast<unsigned long>(node_idx)));
        }

        CCGraphNode::Edge edge;
        edge.target = std::make_shared<CCGraphNode>(CCGraphNode(nodes, shared_from_this(), Private()));
        edge.weight = 0;  // TODO

        edges.emplace_back(std::move(edge));
    }

    return edges;
}

std::shared_ptr<CCGraphNode> CCGraphNode::getParentNode() { return _parent; }

std::vector<std::shared_ptr<reach::ReachNode>> CCGraphNode::getReachableNodes() { return _nodes; }

bool CCGraphNode::isRoot() const { return !_parent; }

bool CCGraphNode::isLeaf() const { return _step == 0; }

}  // namespace fub_reachability_based_planner::driving_corridor
