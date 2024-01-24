#pragma once
#include <boost/coroutine2/all.hpp>
#include <boost/coroutine2/detail/pull_coroutine.hpp>
#include <functional>
#include "coroutine/Generator.h"

namespace fub_reachability_based_planner::coroutine {

template <typename R>
using Yield = std::function<void(const R &)>;

template <typename R>
using YieldFrom = std::function<void(const Generator<R> &)>;

/**
 * A generator function, similar to the implementation in Python.
 * Essentially a wrapper around a function retrieving either/both of
 * Yield and YieldFrom, as well as a variable amount of remaining arguments.
 * Can be called with the remaining arguments, which returns a Generator.
 * This generator can be iterated until exhausted, similarly
 * to iterating generators in Python.
 *
 * @tparam R the return type of the resulting generator
 * @tparam Args the remaining arguments of the function, excluding Yield and YieldFrom.
 */
template <typename R, typename... Args>
class GeneratorFunction {
    /*
     * This is a very slim wrapper around boost/coroutine2.
     * Its main purposes are:
     *  1. Provide an easier to use (less verbose) interface.
     *     Instead of relying on std::bind for the remaining arguments,
     *     a function can be simply wrapped and later called normally.
     *  2. Allow for an easier change of implementation should
     *     a better alternative than boost/coroutine2 become available.
     *     The implementation completely hides the existence of
     *     boost::coroutines2::coroutine<R>::push_type and
     *     boost::coroutines2::coroutine<R>::pull_type. Thus, only this
     *     implementation and none of the remaining code would need to change.
     */

   private:
    using pull_type = typename boost::coroutines2::coroutine<R>::pull_type;
    using push_type = typename boost::coroutines2::coroutine<R>::push_type;
    using pull_coroutine = typename boost::coroutines2::detail::pull_coroutine<R>;
    using boost_iterator = typename pull_coroutine::iterator;

   public:
    /*
     * These are the 3 supported generator function signatures.
     * Either receiving only Yield as the first argument, only YieldFrom,
     * or Yield and YieldFrom as first and second arguments respectively.
     * A variable amount of remaining function specific arguments can follow.
     */
    using FnY = void (*)(Yield<R>, Args...);
    using FnYF = void (*)(YieldFrom<R>, Args...);
    using FnYYF = void (*)(Yield<R>, YieldFrom<R>, Args...);

    GeneratorFunction(FnY fny) { _fny = fny; }

    GeneratorFunction(FnYF fnyf) { _fnyf = fnyf; }

    GeneratorFunction(FnYYF fnyyf) { _fnyyf = fnyyf; }

    Generator<R> operator()(Args... args) {
        std::unique_ptr<pull_type> pull = std::make_unique<pull_type>([this, &args...](push_type & sink) {
            auto yield = [&sink](const R & r) { sink(r); };
            auto yield_from = [&sink](const Generator<R> & generator) {
                // NOTE: This implementation is quite trivial.
                //       At least in Python, greater care must be taken.
                //       See https://peps.python.org/pep-0380/#formal-semantics.
                for (auto & value : generator) {
                    sink(value);
                }
            };

            if (this->_fny.has_value()) {
                _fny.value()(yield, args...);
            } else if (this->_fnyf.has_value()) {
                _fnyf.value()(yield_from, args...);
            } else if (this->_fnyyf.has_value()) {
                _fnyyf.value()(yield, yield_from, args...);
            }
        });

        return Generator<R>(std::move(pull));
    }

   private:
    std::optional<FnY> _fny;
    std::optional<FnYF> _fnyf;
    std::optional<FnYYF> _fnyyf;
};
}  // namespace fub_reachability_based_planner::coroutine
