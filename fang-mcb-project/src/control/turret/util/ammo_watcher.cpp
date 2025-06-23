#include "ammo_watcher.hpp"
#include "util/math/in_range.hpp"

#include "tap/algorithms/math_user_utils.hpp"
namespace control::turret
{
    AmmoWatcher::AmmoWatcher(Referee& referee, const Config& config)
    :   m_referee{referee},
        m_criticalAmmoAmount{config.maximumAmmoAmount},
        m_maxAmmoAmount{config.criticalAmmoAmount},
        m_turretId{config.turretId}
    {
    }

    bool AmmoWatcher::stopRecommended() const
    {
        const bool refereeConnected{m_referee.getRefSerialReceivingData()};

        //If the referee sytem is not connected, do not interfere with functions for testing.
        if(refereeConnected)
        {
            return math::inClosedRange(getAmmoCount(), m_criticalAmmoAmount, m_maxAmmoAmount);
        }
        else
        {
            return false;
        }
    }

    AmmoWatcher::AmmoCount AmmoWatcher::getAmmoCount() const
    {
        const Referee::Rx::TurretData turretData{m_referee.getRobotData().turret};
        switch(m_turretId)
        {
            case TurretId::TURRET_17MM_1:
                return turretData.bulletsRemaining17;
                break;
            case TurretId::TURRET_17MM_2:
                return turretData.bulletsRemaining17;
                break;
            case TurretId::TURRET_42MM:
                return turretData.bulletsRemaining42;
                break;
        }
    }

}