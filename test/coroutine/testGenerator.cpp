#include <gtest/gtest.h>
#include "coroutine/Generator.h"

/**
 * The closest alternative to a Python `range`
 * implementation with Python generators (i.e. yield).
 */
void rangeImplementation(fub_reachability_based_planner::coroutine::Yield<int> yield, int n) {
    for (int i = 0; i < n; i++) {
        yield(i);
    }
}

TEST(GeneratorTest, SupportsYield) {
    fub_reachability_based_planner::coroutine::GeneratorFunction<int, int> range(rangeImplementation);

    int n = 0;
    for (int i : range(5)) {
        n++;
        std::cout << i;
    }

    EXPECT_EQ(n, 5);
}
