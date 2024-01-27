#include <gtest/gtest.h>
#include "coroutine/Generator.h"
#include "coroutine/GeneratorFunction.h"
#include "coroutine/collectors.h"

namespace fub_reachability_based_planner::coroutine {

/**
 * The closest alternative to a Python `range`
 * implementation with Python generators (i.e. yield).
 */
void rangeImplementation(Yield<int> yield, int n) {
    for (int i = 0; i < n; i++) {
        yield(i);
    }
}

GeneratorFunction<int, int> range(rangeImplementation);

/**
 * Simply delegates to range(n) using yield_from.
 */
void delegatingGeneratorImplementation(YieldFrom<int> yield_from, int n) { yield_from(range(n)); }

/**
 * Yields 0..yield_from_inner_after_idx. Then yields 0..inner_range_len-1
 * by delegating to range via yield_from. Then yields yield_from_inner_after_idx+1..outer_range_len-1.
 */
void nestedGeneratorImplementation(Yield<int> yield, YieldFrom<int> yield_from, int outer_range_len,
                                   int inner_range_len, int yield_from_inner_after_idx) {
    for (int i : range(outer_range_len)) {
        yield(i);

        if (i == yield_from_inner_after_idx) {
            yield_from(range(inner_range_len));
        }
    }
}

/**
 * Collects entire generator output as string.
 * No characters are inserted between stringified generator results.
 */
std::string collectAsString(Generator<int> & generator) {
    std::string result;
    for (int i : generator) {
        result.append(std::to_string(i));
    }

    return result;
}

TEST(GeneratorTest, DemoUsage) {
    int n = 0;
    for (int i : range(5)) {
        n++;
    }

    EXPECT_EQ(n, 5);
}

TEST(GeneratorTest, DemoCollectorsUsage) {
    auto generator = range(5);
    auto result = Collectors::list(generator);
    EXPECT_EQ(result, std::vector<int>({0, 1, 2, 3, 4}));
}

TEST(GeneratorTest, SupportsYield) {
    Generator<int> generator = range(5);
    std::string expected = "01234";
    std::string result = collectAsString(generator);

    EXPECT_EQ(expected, result);
}

TEST(GeneratorTest, SupportsYieldFrom) {
    GeneratorFunction<int, int> delegating_generator(delegatingGeneratorImplementation);
    Generator<int> generator = range(5);

    std::string expected = "01234";
    std::string result = collectAsString(generator);

    EXPECT_EQ(expected, result);
}

TEST(GeneratorTest, SupportsBothYieldAndYieldFrom) {
    GeneratorFunction<int, int, int, int> nestedGenerator(nestedGeneratorImplementation);

    int outer_range_len = 5;
    int inner_range_len = 2;
    int yield_from_inner_after_idx = 1;
    auto generator = nestedGenerator(outer_range_len, inner_range_len, yield_from_inner_after_idx);

    std::string expected = "0101234";
    std::string result = collectAsString(generator);

    ASSERT_EQ(result, expected);
}

// TODO: catkin test reports way more tests (total amount) than we really have.
}  // namespace fub_reachability_based_planner::coroutine
