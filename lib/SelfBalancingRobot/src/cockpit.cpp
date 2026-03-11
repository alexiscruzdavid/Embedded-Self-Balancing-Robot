#include "motor_pair_controller.h"
#include "cockpit.h"
#include <receiver_base.h>


/*!
Map a control stick to a parabolic curve to give more control for small values of yaw.

Higher values of alpha increase the effect
    alpha=0 gives a linear response, alpha=1 gives a parabolic (x^2) curve
*/
float Cockpit::map_stick(float stick, float alpha)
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
        _on_off_switch_pressed = true;
    } else {
        if (_on_off_switch_pressed) {
            // motorOnOff false and _onOffPressed true means the  on/off button is being released, so toggle the motor state
            if (ctx.motor_pair_controller.motors_is_on()) {
                ctx.motor_pair_controller.motors_switch_off();
            } else {
                ctx.motor_pair_controller.motors_switch_on();
            }
            _on_off_switch_pressed = false;
        }
    }

    const MotorPairController::control_mode_e control_mode = MotorPairController::CONTROL_MODE_SERIAL_PIDS;
    // alpha=0 gives a linear response, alpha=1 gives a parabolic (x^2) curve
    static constexpr float alpha { 0.2F };
    const MotorPairController::controls_t mpcControls = {
        .tick_count = tick_count,
        .throttle_stick = controls.throttle,
        .roll_stick_degrees = controls.roll * _roll_max_angle_degrees,
        .pitch_stick_degrees = controls.pitch * _pitch_max_angle_degrees,
        .yaw_stickDPS = map_stick(controls.yaw, alpha), // map the YAW stick values to give better control at low stick values
        .control_mode = control_mode
    };
    ctx.motor_pair_controller.update_setpoints(mpcControls);
}

void Cockpit::check_failsafe(uint32_t tick_count, receiver_context_t& ctx)
{
    // _failsafe.phase is initialized FAILSAFE_SWITCH_OFF, so the motors won't turn off if the transmitter hasn't been turned on yet.
    if ((tick_count - _failsafe.tick_count > _failsafe.tick_count_loss_detected_threshold) && (_failsafe.phase != FAILSAFE_SWITCH_OFF)) {
        // We've had 1500 ticks (1.5 seconds) without a packet, so we seem to have lost contact with the transmitter,
        if ((tick_count - _failsafe.tick_count < _failsafe.tick_count_switch_off_threshold)) {
            // first phase of failsafe: set all controls to zero so the vehicle stops and holds its current position
            _failsafe.phase = FAILSAFE_RX_LOSS_DETECTED;
            const MotorPairController::controls_t controls = {
                .tick_count = tick_count,
                .throttle_stick = 0.0F,
                .roll_stick_degrees = 0.0F,
                .pitch_stick_degrees = 0.0F,
                .yaw_stickDPS = 0.0F,
                .control_mode = MotorPairController::CONTROL_MODE_SERIAL_PIDS
             };
            ctx.motor_pair_controller.update_setpoints(controls);
        } else {
            // second phase of failsafe, switch the motors off
            _failsafe.phase = FAILSAFE_SWITCH_OFF; // this will allow us to switch the motors on again if we regain a signal
            ctx.motor_pair_controller.motors_switch_off();
        }
    }
}
