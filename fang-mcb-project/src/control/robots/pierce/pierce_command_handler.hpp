#ifndef FANG_ROBOTICS_MCB_PIERCE_COMMAND_HANDLER_HPP
#define FANG_ROBOTICS_MCB_PIERCE_COMMAND_HANDLER_HPP
#include "pierce.hpp"
#include "drivers.hpp"

#include "tap/control/remote_map_state.hpp"
namespace control
{
    class Pierce::CommandHandler
    {
        using Remote = tap::communication::serial::Remote;
        using RemoteMapState = tap::control::RemoteMapState;
    struct TurretMaps
    {
        RemoteMapState activateBoosterRemoteState;
        RemoteMapState deactivateBoosterRemoteState;
        RemoteMapState startAutofireRemoteMapState;
        RemoteMapState stopAutofireRemoteMapState;
    };
    struct ChassisMaps
    {
        RemoteMapState fieldMecanumModeRemoteState;
        RemoteMapState shurikenModeRemoteState;
    };
    struct Config
    {
        TurretMaps turretMaps;
        ChassisMaps chassisMaps;
    };

        CommandHandler(Drivers& drivers, chassis::ChassisSubsystem& chassis, turret::TurretSubsystem& turret, const Config& config);

        void registerMappings();
        void setDefaultCommands();
    private:

        Drivers& m_drivers;

        turret::AimCommand m_aimCommand;
        turret::ActivateBoosterCommand m_activateBoosterCommand;
        turret::DeactivateBoosterCommand m_deactivateBoosterCommand;
        turret::AutofireCommand m_autofireCommand;
        turret::StopAutofireCommand m_stopAutofireCommand;

        tap::control::PressCommandMapping m_activateBoosterCommandMapping;
        tap::control::PressCommandMapping m_deactivateBoosterCommandMapping;
        tap::control::PressCommandMapping m_activateAutofireCommandMapping;
        tap::control::PressCommandMapping m_stopAutofireCommandMapping;

        chassis::FieldMecanumCommand m_fieldMecanumCommand;
        chassis::ShurikenCommand m_shurikenCommand;

        tap::control::PressCommandMapping m_fieldMecanumCommandMapping;
        tap::control::PressCommandMapping m_shurikenCommandMapping;

    };

}
#endif