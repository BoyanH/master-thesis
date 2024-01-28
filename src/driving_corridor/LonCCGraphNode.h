#pragma once
#include "CCGraphNode.h"

namespace fub_reachability_based_planner::driving_corridor {
class LonCCGraphNode : public CCGraphNode {
   public:
    static std::shared_ptr<LonCCGraphNode> root(std::vector<std::shared_ptr<reach::ReachNode>>,
                                                const std::shared_ptr<std::vector<double>> &);
    explicit LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>>, std::shared_ptr<std::vector<double>>,
                            Private);
    LonCCGraphNode(std::vector<std::shared_ptr<reach::ReachNode>>, const std::shared_ptr<CCGraphNode> &, std::shared_ptr<std::vector<double>> total_drivable_area_at_step, Private);

   protected:
    double getCCWeight(const std::vector<std::shared_ptr<reach::ReachNode>> & component) override;
    Edge makeEdge(const std::vector<std::shared_ptr<reach::ReachNode>> & component, double weight) override;

   private:
    std::shared_ptr<std::vector<double>> _total_drivable_area_at_step;
};
}  // namespace fub_reachability_based_planner::driving_corridor
