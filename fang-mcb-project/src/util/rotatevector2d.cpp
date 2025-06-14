#include "rotatevector2d.hpp"

namespace util
{
    namespace math
    {
        ::math::AbstractVector2D rotateVector2D(const ::math::AbstractVector2D& vector, const Radians& rotationAngle)
        {
            //Rotation matrix
            //https://www.youtube.com/watch?v=1oYEo7PNIBQ
            //I know it's Wikipedia but it's will help wwith the youtube video
            //In general, Wikipedia is pretty good as a math reference, too.
            //https://en.wikipedia.org/wiki/Rotation_matrix

            const float angle{rotationAngle.to<float>()};
            const float rotatedx{vector.x * (std::cos(angle)) - vector.y * (std::sin(angle))};
            const float rotatedy{vector.x * (std::sin(angle)) + vector.y * (std::cos(angle))};

            return ::math::AbstractVector2D{rotatedx, rotatedy};
        }
    }
}