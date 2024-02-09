#pragma once
#include <memory>
#include "Generator.h"

namespace fub_reachability_based_planner::coroutine {
class Collectors {
   public:
    /**
     * Collect all items a generator produces
     * into a std::vector.
     */
    template <typename R>
    static std::vector<R> list(Generator<R> & generator) {
        std::vector<R> result;

        for (auto & item : generator) {
            result.emplace_back(item);
        }

        return result;
    }
};
}  // namespace fub_reachability_based_planner::coroutine
