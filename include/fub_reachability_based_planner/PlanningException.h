#pragma once

#include <iostream>

namespace fub_reachability_based_planner {

class PlanningException : public std::runtime_error {
   public:
    PlanningException(std::string msg):runtime_error(msg.c_str()){}
};
}  // namespace fub_reachability_based_planner
