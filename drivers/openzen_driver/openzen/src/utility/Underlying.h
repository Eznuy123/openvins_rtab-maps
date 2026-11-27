#ifndef utility_Underlying_h
#define utility_Underlying_h

#include <type_traits>

namespace LP {
    template<typename E, class = typename std::enable_if_t<std::is_enum_v<E>>>
    constexpr auto to_underlying(E e)
    {
        return static_cast<std::underlying_type_t<E>>(e);
    }
}

#endif
