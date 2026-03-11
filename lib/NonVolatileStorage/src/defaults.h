#pragma once

#include "cockpit.h"
#include "motor_pair_controller.h"


namespace DEFAULTS {

#if defined(TARGET_M5STACK_FIRE_BALA2)
static constexpr float BALANCE_ANGLE = 2.5F;
#elif defined(TARGET_M5STACK_STICKC_BALAC)
static constexpr float BALANCE_ANGLE = 13.0F;
#else
static constexpr float BALANCE_ANGLE = 0.0F;
#endif

static constexpr MotorPairController::pid_constants_array16_t MOTOR_PAIR_CONTROLLER_PIDS = {{
    {   0,   0,   0,   0,   0 }, // roll angle degrees
    {  80,   0,   0,   0,   0 }, // pitch angle degrees
    {   0,   0,   0, 100,   0 }, // yaw rate dps
    {   0,   0,   0,   0,   0 }, // speed serial dps
    {   0,   0,   0,   0,   0 }, // speed parallel dps
    {   0,   0,   0,   0,   0 }, // position degrees
}};

static constexpr failsafe_config_t FAILSAFE_CONFIG = {
    .throttle_pwm = 1000,
    .throttle_low_delay_deciseconds = 100,
    .recovery_delay_deciseconds = 5,
    .delay_deciseconds = 15,
    .landing_time_seconds = 60,
    .procedure = 0,
    .switch_mode = 0,
};

} // END namespace
