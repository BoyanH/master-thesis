#include <gtest/gtest.h>
#include "coroutine/Generator.h"
#include "coroutine/GeneratorFunction.h"
#include "coroutine/collectors.h"

namespace fub_reachability_based_planner::test::test_coroutine {

/**
 * The closest alternative to a Python `range`
 * implementation with Python generators (i.e. yield).
 */
void rangeImplementation(coroutine::Yield<int> yield, int n) {
    for (int i = 0; i < n; i++) {
        yield(i);
    }
}

coroutine::GeneratorFunction<int, int> range(rangeImplementation);

/**
 * Simply delegates to range(n) using yield_from.
 */
void delegatingGeneratorImplementation(coroutine::YieldFrom<int> yield_from, int n) { yield_from(range(n)); }

/**
 * Yields 0..yield_from_inner_after_idx. Then yields 0..inner_range_len-1
 * by delegating to range via yield_from. Then yields yield_from_inner_after_idx+1..outer_range_len-1.
 */
void nestedGeneratorImplementation(coroutine::Yield<int> yield, coroutine::YieldFrom<int> yield_from,
                                   int outer_range_len, int inner_range_len, int yield_from_inner_after_idx) {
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
std::string collectAsString(coroutine::Generator<int> & generator) {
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

// TODO: extract these and other helpers in separate module, similarly to driving_corridor/utils
//       Come up with a naming convention for this in further tests.

class CopyCounter {
   private:
    int value = 0;

   public:
    CopyCounter() = default;
    CopyCounter(const CopyCounter & other) { value = other.value + 1; };
    int getValue() const { return value; }
};
auto copyCounter = CopyCounter();

void passByReferenceImplementation(coroutine::Yield<int> yield, const CopyCounter & reference) {
    yield(reference.getValue());
}

void passByValueImplementation(coroutine::Yield<int> yield, CopyCounter value) { yield(value.getValue()); }

coroutine::GeneratorFunction<int, const CopyCounter &> passByReference(passByReferenceImplementation);
coroutine::GeneratorFunction<int, CopyCounter> passByValue(passByValueImplementation);
coroutine::GeneratorFunction<int, const CopyCounter &> passByReferenceAndValue(passByValueImplementation);
coroutine::GeneratorFunction<int, CopyCounter> passByValueAndReference(passByReferenceImplementation);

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

// TODO: catkin test reports way more tests (total amount) than we really have.
}  // namespace fub_reachability_based_planner::test::test_coroutine
