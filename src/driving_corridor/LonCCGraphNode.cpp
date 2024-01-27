#include "LonCCGraphNode.h"

#include <utility>

namespace fub_reachability_based_planner::driving_corridor {

LonCCGraphNode::LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes, CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), a_private) {}

LonCCGraphNode::LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes,
                               const std::shared_ptr<CCGraphNode> & parent, CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), parent, a_private) {}

std::shared_ptr<LonCCGraphNode> LonCCGraphNode::root(std::vector<std::shared_ptr<reach::ReachNode>> nodes) {
    return std::make_shared<LonCCGraphNode>(std::move(nodes), Private());
}

CCGraphNode::Edge LonCCGraphNode::makeEdge(const std::vector<std::shared_ptr<reach::ReachNode>> & component,
                                           double weight) {
    Edge edge;
    edge.target = std::make_shared<LonCCGraphNode>(component, shared_from_this(), Private());
    edge.weight = weight;

    return edge;
}

double LonCCGraphNode::getCCWeight(const std::vector<std::shared_ptr<reach::ReachNode>> &) {
    // TODO
    return 0;
}
}  // namespace fub_reachability_based_planner::driving_corridor
