#include "control/turret/turret_input_handler.hpp"

namespace control
{
    namespace turret
    {
        TurretInputHandler::TurretInputHandler(Remote& remote)
        :   m_remote{remote}
        {
        }

        float TurretInputHandler::getPitch() const
        {
            return m_remote.getChannel(Remote::Channel::RIGHT_VERTICAL);
        }

        float TurretInputHandler::getYaw() const
        {
            return m_remote.getChannel(Remote::Channel::RIGHT_HORIZONTAL);
        }

        bool TurretInputHandler::getFire() const
        {
            const float wheelValue{m_remote.getChannel(Remote::Channel::WHEEL)};
            return wheelValue >= mk_firingWheelThreshold;
        }
    }
}