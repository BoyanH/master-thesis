#pragma once
#include <memory>
#include <vector>
#include "fwd/creach.h"

namespace fub_reachability_based_planner::driving_corridor {
using DrivingCorridor = std::vector<reach::ReachNodeList>;
using DrivingCorridorPtr = std::shared_ptr<DrivingCorridor>;

using LongitudinalPlan = std::vector<double>;
using LongitudinalPlanPtr = std::shared_ptr<LongitudinalPlan>;

using DrivableAreaAtStep = std::vector<double>;
using DrivableAreaAtStepPtr = std::shared_ptr<DrivableAreaAtStep>;

using LateralLengthAtStep = DrivableAreaAtStep;
using LateralLengthAtStepPtr = DrivableAreaAtStepPtr;
}  // namespace fub_reachability_based_planner::driving_corridor
