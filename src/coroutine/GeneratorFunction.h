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

template <typename R, typename... Args>
class GeneratorFunction {
   private:
    using pull_type = typename boost::coroutines2::coroutine<R>::pull_type;
    using push_type = typename boost::coroutines2::coroutine<R>::push_type;
    using pull_coroutine = typename boost::coroutines2::detail::pull_coroutine<R>;
    using boost_iterator = typename pull_coroutine::iterator;

   public:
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
