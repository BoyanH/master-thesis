#pragma once
#include <functional>
#include "coroutine/Generator.h"
#include "coroutine/GeneratorFunction.h"

namespace fub_reachability_based_planner::test::test_coroutine {
/**
 * The closest alternative to a Python `range`
 * implementation with Python generators (i.e. yield).
 */
void rangeImplementation(coroutine::Yield<int> yield, int n);

// TODO: `extern` is a bit hacky but I guess alright for test mocks.
extern coroutine::GeneratorFunction<int, int> range;

/**
 * Simply delegates to range(n) using yield_from.
 */
void delegatingGeneratorImplementation(coroutine::YieldFrom<int> yield_from, int n);

/**
 * Yields 0..yield_from_inner_after_idx. Then yields 0..inner_range_len-1
 * by delegating to range via yield_from. Then yields yield_from_inner_after_idx+1..outer_range_len-1.
 */
void nestedGeneratorImplementation(coroutine::Yield<int> yield, coroutine::YieldFrom<int> yield_from,
                                   int outer_range_len, int inner_range_len, int yield_from_inner_after_idx);

/**
 * Collects entire generator output as string.
 * No characters are inserted between stringified generator results.
 */
std::string collectAsString(coroutine::Generator<int> & generator);

/**
 * copy.getValue() := original.getValue() + 1
 */
class CopyCounter {
   private:
    int value = 0;

   public:
    CopyCounter();
    CopyCounter(const CopyCounter & other);
    int getValue() const;
};

/**
 * Implementation of a generator function receiving a Copy argument by reference
 */
void passByReferenceImplementation(coroutine::Yield<int> yield, const CopyCounter & reference);

/**
 * Implementation of a generator function receiving a Copy argument by value
 */
void passByValueImplementation(coroutine::Yield<int> yield, CopyCounter value);

/**
 * Instance of CopyCounter
 */
extern CopyCounter copyCounter;

/**
 * A generator function templated with argument Copy passed by reference
 * and an implementation receiving Copy by reference
 */
extern coroutine::GeneratorFunction<int, const CopyCounter &> passByReference;

/**
 * A generator function templated with argument Copy passed by value
 * and an implementation receiving Copy by value
 */
extern coroutine::GeneratorFunction<int, CopyCounter> passByValue;

/**
 * A generator function templated with argument Copy passed by reference
 * and an implementation receiving Copy by value
 */
extern coroutine::GeneratorFunction<int, const CopyCounter &> passByReferenceAndValue;

/**
 * A generator function templated with argument Copy passed by value
 * and an implementation receiving Copy by reference
 */
extern coroutine::GeneratorFunction<int, CopyCounter> passByValueAndReference;
}  // namespace fub_reachability_based_planner::test::test_coroutine
