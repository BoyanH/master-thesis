#include <gtest/gtest.h>
#include "coroutine/collectors.h"
#include "mocks.h"

namespace fub_reachability_based_planner::test::test_coroutine {
TEST(GeneratorTest, DemoUsage) {
    int n = 0;
    for (int i : range(5)) {
        n++;
    }

    EXPECT_EQ(n, 5);
}

TEST(GeneratorTest, DemoCollectorsUsage) {
    auto generator = range(5);
    auto result = coroutine::Collectors::list(generator);
    EXPECT_EQ(result, std::vector<int>({0, 1, 2, 3, 4}));
}

TEST(GeneratorTest, SupportsYield) {
    coroutine::Generator<int> generator = range(5);
    std::string expected = "01234";
    std::string result = collectAsString(generator);

    EXPECT_EQ(expected, result);
}

TEST(GeneratorTest, SupportsYieldFrom) {
    coroutine::GeneratorFunction<int, int> delegating_generator(delegatingGeneratorImplementation);
    coroutine::Generator<int> generator = range(5);

    std::string expected = "01234";
    std::string result = collectAsString(generator);

    EXPECT_EQ(expected, result);
}

TEST(GeneratorTest, SupportsBothYieldAndYieldFrom) {
    coroutine::GeneratorFunction<int, int, int, int> nestedGenerator(nestedGeneratorImplementation);

    int outer_range_len = 5;
    int inner_range_len = 2;
    int yield_from_inner_after_idx = 1;
    auto generator = nestedGenerator(outer_range_len, inner_range_len, yield_from_inner_after_idx);

    std::string expected = "0101234";
    std::string result = collectAsString(generator);

    ASSERT_EQ(result, expected);
}

TEST(GeneratorTest, ArgumentsAreNotCopiedWhenSignatureUsesReference) {
    for (auto & el : passByReference(copyCounter)) {
        EXPECT_EQ(el, 0);
    }
}

TEST(GeneratorTest, ArgumentsAreCopiedOnceWhenImplementationDefinedWithoutReference) {
    for (auto & el : passByReferenceAndValue(copyCounter)) {
        EXPECT_EQ(el, 1);
    }
}

TEST(GeneratorTest, ArgumentsAreCopiedTwiceWhenGeneratorFunctionIsTemplatedWithoutReference) {
    for (auto & el : passByValueAndReference(copyCounter)) {
        EXPECT_EQ(el, 2);
    }
}

TEST(GeneratorTest, ArgumentsAreCopied3TimesInTotalWhenNotUsingReferences) {
    for (auto & el : passByValue(copyCounter)) {
        EXPECT_EQ(el, 3);
    }
}
}  // namespace fub_reachability_based_planner::test::test_coroutine
