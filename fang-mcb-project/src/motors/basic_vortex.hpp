#ifndef FANG_ROBOTICS_MCB_MOTORS_BASIC_VORTEX_HPP
#define FANG_ROBOTICS_MCB_MOTORS_BASIC_VORTEX_HPP
#include "unitaliases.hpp"
#include "drivers.hpp"

#include "util/math/cool_lerp.hpp"

#include "trap/communication/pwm_data.hpp"
namespace motors
{
    /**
     * Simple bidirectional driver for the vortex80aesc controller
     */
    class BasicVortex
    {
    public:
        BasicVortex(Drivers& drivers, const trap::gpio::PwmData& pwmData);
        void setSpeed(float speedPercentage);
        void sendArmingSignal();
    private:
        void setPulsePeriod(const Microseconds& period);

        static constexpr Microseconds mk_bidirectionalArmingSignal{1500};
        //Maps speed percentage to microseoncds
        static constexpr math::CoolLerp::Vector2D mk_bidirectionalData1{-1.0, 1000};
        static constexpr math::CoolLerp::Vector2D mk_bidirectionalData2{1.0, 2000};
        const math::CoolLerp mk_bidirectionalMap{mk_bidirectionalData1, mk_bidirectionalData2};
        Drivers& m_drivers;
        Microseconds mk_pulsePeriod;
        const tap::gpio::Pwm::Pin mk_pin;
    };
}
#endif