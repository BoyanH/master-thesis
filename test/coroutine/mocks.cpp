#include "mocks.h"

namespace fub_reachability_based_planner::test::test_coroutine {

void rangeImplementation(coroutine::Yield<int> yield, int n) {
    for (int i = 0; i < n; i++) {
        yield(i);
    }
}

coroutine::GeneratorFunction<int, int> range(rangeImplementation);

void delegatingGeneratorImplementation(coroutine::YieldFrom<int> yield_from, int n) { yield_from(range(n)); }

void nestedGeneratorImplementation(coroutine::Yield<int> yield, coroutine::YieldFrom<int> yield_from,
                                   int outer_range_len, int inner_range_len, int yield_from_inner_after_idx) {
    for (int i : range(outer_range_len)) {
        yield(i);

        if (i == yield_from_inner_after_idx) {
            yield_from(range(inner_range_len));
        }
    }
}

std::string collectAsString(coroutine::Generator<int> & generator) {
    std::string result;
    for (int i : generator) {
        result.append(std::to_string(i));
    }

    return result;
}

CopyCounter::CopyCounter() = default;
CopyCounter::CopyCounter(const CopyCounter & other) { value = other.value + 1; }
int CopyCounter::getValue() const { return value; }

void passByReferenceImplementation(coroutine::Yield<int> yield, const CopyCounter & reference) {
    yield(reference.getValue());
}

void passByValueImplementation(coroutine::Yield<int> yield, CopyCounter value) { yield(value.getValue()); }

CopyCounter copyCounter = CopyCounter();
coroutine::GeneratorFunction<int, const CopyCounter &> passByReference(passByReferenceImplementation);
coroutine::GeneratorFunction<int, CopyCounter> passByValue(passByValueImplementation);
coroutine::GeneratorFunction<int, const CopyCounter &> passByReferenceAndValue(passByValueImplementation);
coroutine::GeneratorFunction<int, CopyCounter> passByValueAndReference(passByReferenceImplementation);
}  // namespace fub_reachability_based_planner::test::test_coroutine
