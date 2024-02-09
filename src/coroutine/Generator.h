#pragma once
#include <boost/coroutine2/all.hpp>
#include <boost/coroutine2/detail/pull_coroutine.hpp>

namespace fub_reachability_based_planner::coroutine {

/**
 * Can be iterated to retrieve values of type R until exhausted.
 * @tparam R return type of generated (yielded) values
 */
template <typename R>
class Generator {
    /*
     * This implementation simply delegates to the given
     * boost::coroutines2::coroutine<R>::pull_type instance.
     * The only reason this class exists is to allow an easier change to a
     * different implementation, independent of boost/coroutine2.
     */

   private:
    using pull_type = typename boost::coroutines2::coroutine<R>::pull_type;
    std::unique_ptr<pull_type> _pull;

    class iterator {
       private:
        using pull_coroutine = typename boost::coroutines2::detail::pull_coroutine<R>;
        using boost_iterator = typename pull_coroutine::iterator;
        boost_iterator _it;

       public:
        explicit iterator(boost_iterator it) { _it = it; };

        // type traits for an iterator
        using iterator_category = std::input_iterator_tag;
        using value_type = typename std::remove_reference<R>::type;
        using difference_type = std::ptrdiff_t;
        using pointer = value_type *;
        using reference = value_type &;
        using pointer_t = pointer;
        using reference_t = reference;

        bool operator==(iterator const & other) const noexcept { return other._it == _it; }

        bool operator!=(iterator const & other) const noexcept { return other._it != _it; }

        iterator & operator++() {
            ++_it;
            return *this;
        }

        void operator++(int) { _it++; }

        reference_t operator*() const noexcept { return _it.operator*(); }

        pointer_t operator->() const noexcept { return _it.operator->(); }
    };

   public:
    explicit Generator(std::unique_ptr<pull_type> pull) { _pull = std::move(pull); };

    iterator begin() const {
        auto it = boost::coroutines2::detail::begin(*_pull);
        return iterator(it);
    }

    iterator end() const {
        auto it = boost::coroutines2::detail::end(*_pull);
        return iterator(it);
    }
};
}  // namespace fub_reachability_based_planner::coroutine
