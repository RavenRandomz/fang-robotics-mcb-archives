#ifndef FANG_ROBOTICS_MCB_FEEDER_CONFIG_HPP
#define FANG_ROBOTICS_MCB_FEEDER_CONFIG_HPP
#include "control/turret/feeder_system.hpp"
#include "wrap/trap/motor/dji_m2006.hpp"

#include "unitaliases.hpp"
namespace control
{
    using namespace units::literals;
    static constexpr trap::motor::DjiSpeedPid::Config k_feederMotorPidConfig
    {
        5,
        100,
        0,
        100,
        trap::motor::DjiM2006::k_maxOutput
    };

    static constexpr trap::motor::DjiM2006::Config k_feederMotorConfig
    { 
        tap::motor::MOTOR3,
        tap::can::CanBus::CAN_BUS1,
        "Feeder Motor",
        false,
        trap::motor::DjiM2006::k_factoryGearboxRatio,
        k_feederMotorPidConfig
    };

    static constexpr turret::FeederSystem::Config k_feederConfig
    {
        1,
        1_Hz,
        k_feederMotorConfig
    };
}
#endif