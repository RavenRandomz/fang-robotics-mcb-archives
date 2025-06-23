#ifndef FANG_ROBOTICS_MCB_TURRET_UTIL_AMMO_WATCHER_HPP
#define FANG_ROBOTICS_MCB_TURRET_UTIL_AMMO_WATCHER_HPP
#include "control/turret/data/turret_id.hpp"
#include "tap/communication/serial/ref_serial.hpp"
namespace control::turret
{
    class AmmoWatcher
    {
    public:
        using AmmoCount = uint16_t;
        using Referee = tap::communication::serial::RefSerial;
        /**
         * Why is there maximum ammo? Because DJI sends the remaining ammo
         * as a signed integer, so when it goes into the negative, it
         * wraps around a crap-ton to over 9000. By having a maximum ammo count,
         * this prevents the stop recommendation to immediately being elminated
         * when it is well above criticalAmmoAmount due to an overflow.
         * 
         * This is a HACK to solve a DJI HACK. Taproot
         */
        struct Config
        {
            AmmoCount criticalAmmoAmount;
            AmmoCount maximumAmmoAmount;
            TurretId turretId;
        };
        /**
         * The critical heat limit triggers a full disabling
         * of the feeder motor
         */
        AmmoWatcher(Referee& referee, const Config& config);

        /**
         * If the the ammo is out of range, recommend stop.
         *
         * If the referee system is not connected, it will NOT
         * recommend a stop.
         */
        bool stopRecommended() const;

    private:
        AmmoCount getAmmoCount() const;
        Referee& m_referee;
        const AmmoCount m_criticalAmmoAmount;
        const AmmoCount m_maxAmmoAmount;
        const TurretId m_turretId;
    };
}
#endif