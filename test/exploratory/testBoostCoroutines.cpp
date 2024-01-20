#include <gtest/gtest.h>
#include <boost/coroutine2/all.hpp>
#include <boost/coroutine2/detail/pull_coroutine.hpp>

typedef boost::coroutines2::coroutine< int > coro_t;

/**
 * The closest alternative to a Python `range`
 * implementation with Python generators (i.e. yield).
 */
void rangeCoroutine(coro_t::push_type & yield, int n) {
    for (int i = 0; i < n; i++) {
        yield(i);
    }
}

/**
 * Simple wrapper around rangeCoroutine to make interface nicer to use,
 * i.e. without std::bind and having to declare a pull_type.
 * Serves as a motivation for a more generic wrapper.
 */
coro_t::pull_type range(int n) {
    coro_t::pull_type coroutine{std::bind(rangeCoroutine, std::placeholders::_1, n)};
    return coroutine;
}

/**
 * Boost independent implementation of a Python generator similar
 * to rangeCoroutine
 */
void rangeSimple(std::function<void(const int &)> yield, int n) {
    for (int i = 0; i < n; i++) {
        yield(i);
    }
}

/**
 * A waaay to complex approach for automatically wrapping a boost independent generator implementation
 * such as rangeSimple above. The wrapped function accepts just arguments and returns a pull_type
 * that can be iterated.
 *
 * TODO: why does the argument to generator have to be a function pointer (via signature) and not a std::function
 * TODO: We should be able to extract this functionality in a Generator class, providing a virtual method
 *       instead of wrapping a function with another (which is more of a thing in Python but as evident ugly in C++)
 */
template<typename R, typename ...Args>
std::function<typename boost::coroutines2::coroutine<R>::pull_type(Args...)> generator(void(*function)(std::function<void(const R &)>, Args...)) {
    // typenames for pull & push
    using coro = boost::coroutines2::coroutine<R>;
    using pull_type = typename coro::pull_type;
    using push_type = typename coro::push_type;

    // The function to be returned.
    // 1) creates a new version of function bound to given ...args.
    // 2) then returns a pull_type with function's first argument being delegated to the given sink
    auto delegator = [&function](Args&&... args){
        pull_type delegated(
            [&function, &args...](push_type & sink) {
                // TODO: ensure correct parameter forwarding...
                auto callSink= [&sink](const R & r){sink(r);};
                function(callSink, std::forward<decltype(args)>(args)...);
            });
        return delegated;
    };
    return delegator;
}

TEST(BoostCoroutine, BasicCoroutineInterface) {
    // See https://www.boost.org/doc/libs/1_78_0/libs/coroutine2/doc/html/coroutine2/motivation.html#coroutine2.motivation.chaining_coroutines
    // The pull_coroutine only handles passing the push_type argument, we need to bind any other arguments we need.
    // A bit nasty, which justifies writing a wrapper around the functionality for the simple case of generators.
    coro_t::pull_type rangeTwo{std::bind(rangeCoroutine, std::placeholders::_1, 2)};

    // Already initialized, no need to resume to get next result
    // (no need for rangeTwo())
    // Has result
    ASSERT_TRUE(rangeTwo) << "range(2)[0] != nullptr";
    // Which is the first number of the range
    EXPECT_EQ(rangeTwo.get(), 0) << "range(2)[0] == 0";

    EXPECT_EQ(rangeTwo.get(), 0) << "get() does not resume coroutine";

    // When resumed
    rangeTwo();
    // Still has result
    ASSERT_TRUE(rangeTwo) << "range(2)[1] != nullptr";
    // Which is the second number of the range
    EXPECT_EQ(rangeTwo.get(), 1) << "range(2)[1] == 1";

    // But when resumed further
    rangeTwo();
    // No longer has anything to offer
    EXPECT_FALSE(rangeTwo) << "range(2)[2] == nullptr";
}

TEST(BoostCoroutine, IteratingCoroutines) {
    coro_t::pull_type rangeTen{std::bind(rangeCoroutine, std::placeholders::_1, 10)};

    ASSERT_TRUE(rangeTen) << "range(10) is not exhausted prior to iteration";

    int n = 0;
    for (auto & i : rangeTen) {
        n++;
    }

    EXPECT_EQ(n, 10) << "range(10).size() == 10";
    EXPECT_FALSE(rangeTen) << "range(10) exhausted after iteration";
}

TEST(BoostCoroutine, SimplifiedGeneratorInterface) {
    int n = 0;
    // yeah, range(10) seems nice, but check definition - it's hard-coded
    for (auto & i : range(10)) {
        n++;
    }

    EXPECT_EQ(n, 10) << "range(10).size() == 10";
}

TEST(BoostCoroutine, BoostIndependentImplementationWithSimpleInterface) {
    int n = 0;
    int last;
    // that really is somewhat nicer, but return value is again pull_type
    auto range = generator(rangeSimple);
    for (auto & i : range(15)) {
        n++;
        last = i;
    }

    EXPECT_EQ(n, 15) << "range(15).size() == 15";
    EXPECT_EQ(last, 14) << "range(15)[14] == 15";
}
