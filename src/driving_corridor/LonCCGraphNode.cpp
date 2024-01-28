#include "LonCCGraphNode.h"
#include <utility>
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::driving_corridor {

LonCCGraphNode::LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes,
                               std::shared_ptr<std::vector<double>> total_drivable_area_at_step,
                               CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), a_private) {
    _total_drivable_area_at_step = std::move(total_drivable_area_at_step);
}

LonCCGraphNode::LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>> nodes,
                               const std::shared_ptr<CCGraphNode> & parent, std::shared_ptr<std::vector<double>> total_drivable_area_at_step, CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), parent, a_private) {
    _total_drivable_area_at_step = std::move(total_drivable_area_at_step);
}

std::shared_ptr<LonCCGraphNode> LonCCGraphNode::root(
    std::vector<std::shared_ptr<reach::ReachNode>> nodes,
    const std::shared_ptr<std::vector<double>> & total_drivable_area_at_step) {
    return std::make_shared<LonCCGraphNode>(std::move(nodes), total_drivable_area_at_step, Private());
}

CCGraphNode::Edge LonCCGraphNode::makeEdge(const std::vector<std::shared_ptr<reach::ReachNode>> & component,
                                           double weight) {
    Edge edge;
    edge.target = std::make_shared<LonCCGraphNode>(component, shared_from_this(), _total_drivable_area_at_step, Private());
    edge.weight = weight;

    return edge;
}

double LonCCGraphNode::getCCWeight(const std::vector<std::shared_ptr<reach::ReachNode>> & component) {
    // TODO: Discuss this and other metrics with Stephan
    double total_area_at_successor_step = _total_drivable_area_at_step->at(static_cast<unsigned long>(_step - 1));
    double component_area = geometry::getArea(component);
    double area_lost = total_area_at_successor_step - component_area;
    return area_lost;
}
}  // namespace fub_reachability_based_planner::driving_corridor
