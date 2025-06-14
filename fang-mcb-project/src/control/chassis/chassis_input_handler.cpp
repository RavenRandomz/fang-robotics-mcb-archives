#include "chassis_input_handler.hpp"

#include "unitaliases.hpp"
#include "mathaliases.hpp"

namespace control
{
    namespace chassis
    {

        ChassisInputHandler::ChassisInputHandler(Remote& remote)
            : m_remote{remote}
        {
        }

        math::AbstractVector2D ChassisInputHandler::getRemoteTranslation() const
        {
            const float xTranslationScale{m_remote.getChannel(Remote::Channel::RIGHT_HORIZONTAL)};
            const float yTranslationScale{m_remote.getChannel(Remote::Channel::RIGHT_VERTICAL)};

            return math::AbstractVector2D{xTranslationScale, yTranslationScale};
        }

        float ChassisInputHandler::getRemoteAngularDisplacement() const
        {
            //Counterclockwise is positiev
            const float angularDisplacementScale{-m_remote.getChannel(Remote::Channel::LEFT_HORIZONTAL)};
            return angularDisplacementScale;
        }

        float ChassisInputHandler::getRemoteRotation() const
        {
            const float rotationScale{-m_remote.getChannel(Remote::Channel::LEFT_HORIZONTAL)};
            return rotationScale;
        }
    }// namespce chassis
}// namespace control