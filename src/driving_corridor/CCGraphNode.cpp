#include "CCGraphNode.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::driving_corridor {

CCGraphNode::CCGraphNode(ReachNodeList nodes, Private) : _nodes(std::move(nodes)) {
    if (_nodes.empty()) {
        throw std::runtime_error("DCGraphNode expects a non-empty connected component of reachable nodes");
    }

    _step = _nodes.at(0)->step;
}

CCGraphNode::CCGraphNode(ReachNodeList nodes, const std::shared_ptr<CCGraphNode> & parent, Private a_private)
    : CCGraphNode(std::move(nodes), a_private) {
    _parent = parent;
}

std::vector<CCGraphNode::Edge> CCGraphNode::getOutgoingEdges() {
    if (isLeaf()) {
        return {};
    }

    ReachNodeList all_parents_nodes = getPredecessorReachNodes();

    auto parent_connected_components = geometry::getConnectedComponents(all_parents_nodes);
    std::vector<CCGraphNode::Edge> edges;

    for (auto & component : parent_connected_components) {
        ReachNodeList nodes;
        for (int node_idx : component) {
            nodes.emplace_back(all_parents_nodes.at(static_cast<unsigned long>(node_idx)));
        }

        double edgeWeight = getCCWeight(nodes);
        CCGraphNode::Edge edge = makeEdge(nodes, edgeWeight);
        edges.emplace_back(std::move(edge));
    }

    return edges;
}

std::shared_ptr<CCGraphNode> CCGraphNode::getParentNode() { return _parent; }

std::vector<std::shared_ptr<reach::ReachNode>> CCGraphNode::getReachableNodes() { return _nodes; }

bool CCGraphNode::isRoot() const { return !_parent; }

bool CCGraphNode::isLeaf() const { return _step == 0; }

std::vector<std::shared_ptr<reach::ReachNode>> CCGraphNode::getPredecessorReachNodes() {
    ReachNodeList all_parents_nodes;
    for (auto & node : _nodes) {
        auto parent_nodes = node->vec_nodes_parent();
        all_parents_nodes.insert(all_parents_nodes.end(), parent_nodes.begin(), parent_nodes.end());
    }

    return all_parents_nodes;
}

}  // namespace fub_reachability_based_planner::driving_corridor
