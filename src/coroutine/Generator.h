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

    iterator begin() const {
        auto it = boost::coroutines2::detail::begin(*_pull);
        return iterator(it);
    }

    iterator end() const {
        auto it = boost::coroutines2::detail::end(*_pull);
        return iterator(it);
    }
};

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
            }
            else if (this->_fnyf.has_value()) {
                _fnyf.value()(yield_from, args...);
            }
            else if (this->_fnyyf.has_value()) {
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
