#pragma once
#include <boost/coroutine2/all.hpp>
#include <boost/coroutine2/detail/pull_coroutine.hpp>
#include <functional>

namespace fub_reachability_based_planner::coroutine {

template <typename R>
class Generator {
   private:
    using pull_type = typename boost::coroutines2::coroutine<R>::pull_type;
    std::unique_ptr<pull_type> _pull;

    class iterator {
       private:
        using pull_coroutine = typename boost::coroutines2::detail::pull_coroutine<R>;
        using boost_iterator = typename pull_coroutine::iterator;
        boost_iterator _it;

       public:
        iterator(boost_iterator it) { _it = it; };

        // type traits for an iterator
        typedef std::input_iterator_tag iterator_category;
        typedef typename std::remove_reference<R>::type value_type;
        typedef std::ptrdiff_t difference_type;
        typedef value_type * pointer;
        typedef value_type & reference;
        typedef pointer pointer_t;
        typedef reference reference_t;

        bool operator==(iterator const & other) const noexcept { return other._it == _it; }

        bool operator!=(iterator const & other) const noexcept { return other._it != _it; }

        iterator & operator++() {
            ++_it;
            return *this;
        }

        void operator++(int i) { _it++; }

        reference_t operator*() const noexcept { return _it.operator*(); }

        pointer_t operator->() const noexcept { return _it.operator->(); }
    };

   public:
    Generator(std::unique_ptr<pull_type> pull) { _pull = std::move(pull); };

    iterator begin() {
        auto it = boost::coroutines2::detail::begin(*_pull);
        return iterator(it);
    }

    iterator end() {
        auto it = boost::coroutines2::detail::end(*_pull);
        return iterator(it);
    }
};

template <typename R>
using Yield = std::function<void(const R &)>;

template <typename R>
using YieldFrom = std::function<void(Generator<R>)>;

template <typename R, typename... Args>
class GeneratorFunction {
   private:
    using pull_type = typename boost::coroutines2::coroutine<R>::pull_type;
    using push_type = typename boost::coroutines2::coroutine<R>::push_type;
    using pull_coroutine = typename boost::coroutines2::detail::pull_coroutine<R>;
    using boost_iterator = typename pull_coroutine::iterator;

   public:
    using Fn = void (*)(Yield<R>, YieldFrom<R>, Args...);

    GeneratorFunction(Fn fn) { _fn = fn; }

    Generator<R> operator()(Args... args) {
        Fn fn = _fn;
        std::unique_ptr<pull_type> pull = std::make_unique<pull_type>([&fn, &args...](push_type & sink) {
            auto delegateSingleValueToSink = [&sink](const R & r) { sink(r); };
            auto delegateGeneratorToSink = [&sink](Generator<R> generator) {
                for (auto & value : generator) {
                    sink(value);
                }
            };
            fn(delegateSingleValueToSink, delegateGeneratorToSink, args...);
        });

        return Generator<R>(std::move(pull));
    }

   private:
    Fn _fn;
};
}  // namespace fub_reachability_based_planner::coroutine
