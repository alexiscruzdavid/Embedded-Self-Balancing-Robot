#include "motor_pair_controller.h"
#include "cockpit.h"
#include <receiver_base.h>


/*!
Map a control stick to a parabolic curve to give more control for small values of yaw.

Higher values of alpha increase the effect
    alpha=0 gives a linear response, alpha=1 gives a parabolic (x^2) curve
*/
float Cockpit::mapStick(float stick, float alpha)
{
    stick *= 1.0F - alpha*(1.0F - (stick < 0.0F ? - stick : stick));
    return stick;
}

/*!
Called from within ReceiverTask::loop()
*/
void Cockpit::update_controls(uint32_t tick_count, const ReceiverBase& receiver, receiver_context_t& ctx)
{
    const receiver_controls_t controls = receiver.get_controls();

    // failsafe handling
    _failsafe.phase = FAILSAFE_IDLE; // we've received a packet, so exit failsafe if we were in it
    _failsafe.tick_count = tick_count;

    if (ctx.receiver.get_switch(ReceiverBase::MOTOR_ON_OFF_SWITCH)) {
        _onOffSwitchPressed = true;
    } else {
        if (_onOffSwitchPressed) {
            // motorOnOff false and _onOffPressed true means the  on/off button is being released, so toggle the motor state
            if (ctx.motor_pair_controller.motorsIsOn()) {
                ctx.motor_pair_controller.motorsSwitchOff();
            } else {
                ctx.motor_pair_controller.motorsSwitchOn();
            }
            _onOffSwitchPressed = false;
        }
    }

    const MotorPairController::control_mode_e controlMode = MotorPairController::CONTROL_MODE_SERIAL_PIDS;
    // alpha=0 gives a linear response, alpha=1 gives a parabolic (x^2) curve
    static constexpr float alpha { 0.2F };
    const MotorPairController::controls_t mpcControls = {
        .tickCount = tick_count,
        .throttleStick = controls.throttle,
        .rollStickDegrees = controls.roll * _rollMaxAngleDegrees,
        .pitchStickDegrees = controls.pitch * _pitchMaxAngleDegrees,
        .yawStickDPS = mapStick(controls.yaw, alpha), // map the YAW stick values to give better control at low stick values
        .controlMode = controlMode
    };
    ctx.motor_pair_controller.updateSetpoints(mpcControls);
}

void Cockpit::check_failsafe(uint32_t tick_count, receiver_context_t& ctx)
{
    // _failsafe.phase is initialized FAILSAFE_SWITCH_OFF, so the motors won't turn off if the transmitter hasn't been turned on yet.
    if ((tick_count - _failsafe.tick_count > _failsafe.tick_countLossDetectedThreshold) && (_failsafe.phase != FAILSAFE_SWITCH_OFF)) {
        // We've had 1500 ticks (1.5 seconds) without a packet, so we seem to have lost contact with the transmitter,
        if ((tick_count - _failsafe.tick_count < _failsafe.tick_countSwitchOffThreshold)) {
            // first phase of failsafe: set all controls to zero so the vehicle stops and holds its current position
            _failsafe.phase = FAILSAFE_RX_LOSS_DETECTED;
            const MotorPairController::controls_t controls = {
                .tickCount = tick_count,
                .throttleStick = 0.0F,
                .rollStickDegrees = 0.0F,
                .pitchStickDegrees = 0.0F,
                .yawStickDPS = 0.0F,
                .controlMode = MotorPairController::CONTROL_MODE_SERIAL_PIDS
             };
            ctx.motor_pair_controller.updateSetpoints(controls);
        } else {
            // second phase of failsafe, switch the motors off
            _failsafe.phase = FAILSAFE_SWITCH_OFF; // this will allow us to switch the motors on again if we regain a signal
            ctx.motor_pair_controller.motorsSwitchOff();
        }
    }
}
