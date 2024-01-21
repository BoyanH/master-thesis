#include <gtest/gtest.h>
#include "coroutine/Generator.h"

/**
 * The closest alternative to a Python `range`
 * implementation with Python generators (i.e. yield).
 */
void rangeImplementation(fub_reachability_based_planner::coroutine::Yield<int> yield,
                         fub_reachability_based_planner::coroutine::YieldFrom<int> yield_from, int n) {
    for (int i = 0; i < n; i++) {
        yield(i);
    }
}

void nestedGeneratorImplementation(fub_reachability_based_planner::coroutine::Yield<int> yield,
                                   fub_reachability_based_planner::coroutine::YieldFrom<int> yield_from,
                                   int outer_range_len, int inner_range_len, int yield_from_inner_after_idx) {
    fub_reachability_based_planner::coroutine::GeneratorFunction<int, int> range(rangeImplementation);
    for (int i : range(outer_range_len)) {
        yield(i);

        if (i == yield_from_inner_after_idx) {
            yield_from(range(inner_range_len));
        }
    }
}

TEST(GeneratorTest, SupportsYield) {
    fub_reachability_based_planner::coroutine::GeneratorFunction<int, int> range(rangeImplementation);

    int n = 0;
    for (int i : range(5)) {
        n++;
    }

    EXPECT_EQ(n, 5);
}

TEST(GeneratorTest, SupportsYieldFrom) {
    fub_reachability_based_planner::coroutine::GeneratorFunction<int, int, int, int> nestedGenerator(
        nestedGeneratorImplementation);

    int outer_range_len = 5;
    int inner_range_len = 2;
    int yield_from_inner_after_idx = 1;
    auto generator = nestedGenerator(outer_range_len, inner_range_len, yield_from_inner_after_idx);

    std::string expected = "0101234";
    std::string result;
    for (int i : generator) {
        result.append(std::to_string(i));
    }

    ASSERT_EQ(result, expected);
}
