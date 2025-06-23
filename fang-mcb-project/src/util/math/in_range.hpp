#ifndef FANG_ROBOTICS_MCB_UTIL_MATH_IN_RANGE_HPP
#define FANG_ROBOTICS_MCB_UTIL_MATH_IN_RANGE_HPP
namespace math
{
    template<typename T>
    /**
     * Calculates if T is an element of [min, max]
     */
    inline bool inClosedRange(T value, T min, T max)
    {
        return (min <= value) && (value <= max);
    }
}

#endif