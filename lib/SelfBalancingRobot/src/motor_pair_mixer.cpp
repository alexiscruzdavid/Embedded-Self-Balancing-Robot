#include "motor_pair_mixer.h"

#include "motor_pair_base.h"
#include <motor_mixer_message_queue.h>
#include <time_microseconds.h>

#if !defined(FRAMEWORK_TEST)
//#define SERIAL_OUTPUT
#if defined(SERIAL_OUTPUT)
#include <HardwareSerial.h>
#endif
#endif


void MotorPairMixer::output_to_motors(const motor_mixer_message_queue_item_t& queue_item, RpmFilters* rpm_filters, float delta_t, uint32_t tick_count, Debug& debug)
{
    (void)rpm_filters;
    (void)debug;
    const motor_mixer_commands_t commands {
        .throttle  = queue_item.throttle,
        // scale roll, pitch, and yaw from DPS range to [-1.0F, 1.0F]
        .roll   = queue_item.roll_dps,
        .pitch  = queue_item.pitch_dps,
        .yaw    = queue_item.yaw_dps
    };
    outputToMotors(commands, delta_t, tick_count);
}

void MotorPairMixer::outputToMotors(const motor_mixer_commands_t& commands, float deltaT, uint32_t tickCount)
{
    (void)deltaT;
    _throttleCommand = commands.throttle;

    // Disable the motors if the pitchAngle exceeds the switchOffAngle.
    // Don't switch on again for at least 2 seconds after robot falls over (ie don't switch on if it falls over and bounces back up again).
    static constexpr uint32_t robotDebounceIntervalMs = 2000;
    _motorsIsDisabled = (fabsf(_pitchAngleDegreesRaw) >= _motorSwitchOffAngleDegrees) || ((tickCount - _motorSwitchOffTickCount) < robotDebounceIntervalMs);

    if (_motorsIsOn && !_motorsIsDisabled) {
        _motorSwitchOffTickCount = 0; // reset the bounce prevention tickcount

        _power_left  = commands.pitch + commands.throttle - commands.yaw;
        _power_right = commands.pitch + commands.throttle + commands.yaw;

        // filter the power input into the motors so they run more smoothly.
        const float power_leftFiltered = _power_leftFilter.filter(_power_left);
        const float power_rightFiltered = _power_rightFilter.filter(_power_right);
        const time_us32_t timeMicroseconds0 = time_us();
        _motorPair.setPower(power_leftFiltered, power_rightFiltered);
        _outputPowerTimeMicroseconds = time_us() - timeMicroseconds0; // for instrumentation
    } else {
        if (_motorSwitchOffTickCount == 0) { // the motors haven't already been switched off
            // Record the current tickCount so we can stop the motors turning back on if the robot bounces back up after it falls over.
            _motorSwitchOffTickCount = tickCount;
        }
        // Motors switched off, so set everything to zero, ready for motors to be switched on again.
        _motorPair.setPower(0.0F, 0.0F);
        _outputPowerTimeMicroseconds = 0;
        _power_left  = 0.0F;
        _power_right = 0.0F;
        _power_leftFilter.reset();
        _power_rightFilter.reset();
    }
#if defined(SERIAL_OUTPUT)
    static int loopCount {0};
    ++loopCount;
    if (loopCount == 1) {
        loopCount = 0;

    //Serial.printf(">pitchPidErrorP:%8.2f, pidErrorI:%8.2f, pidErrorD:%8.2f, update:%8.2f\r\n",
    //    _pitchPID.get_error().P, _pitchPID.get_error().I, _pitchPID.get_error().D, _commands[PITCH_ANGLE_DEGREES]);

    //Serial.printf(">pitchSetpoint:%7.2f, pitchAngleDegrees:%6.2f, pitchOutput:%8.4f, speedSetpoint:%7.2f, speedOutput:%7.3f, speed_error:%7.3f\r\n",
    //   _pitchPID.get_setpoint(), _pitchAngleDegreesRaw, _commands[PITCH_ANGLE_DEGREES], _PIDS[SPEED_DPS].get_setpoint(), _commands[SPEED_DPS], _PIDS[SPEED_DPS].get_error().P/_PIDS[SPEED_DPS].getP());

    //Serial.printf(">pitchSetpoint:%7.2f, pitchAngleDegrees:%6.2f, pitchOutput:%8.4f, speedSetpoint:%7.2f, speedOutput:%7.3f\r\n",
    //   _pitchPID.get_setpoint(), _pitchAngleDegreesRaw, _commands[PITCH_ANGLE_DEGREES], _PIDS[SPEED_DPS].get_setpoint(), _commands[SPEED_DPS]);

    //Serial.printf(">pitchAngleDegrees:%6.2f, pitchOutput:%6.3f, speedDPS:%5.0F, speedOutput:%8.5f\r\n",
    //    _pitchAngleDegreesRaw, _commands[PITCH_ANGLE_DEGREES], _speedDPS, _commands[SPEED_DPS]);

    Serial.printf(">speed:%8.2f, setpoint:%8.2f, pidErrorP:%8.2f, update:%8.2f, eL:%d, eR:%d\r\n",
        _speedDPS, _PIDS[SPEED_DPS].get_setpoint(), _PIDS[SPEED_DPS].get_error().P, _commands[SPEED_DPS], _encoder_left_delta, _encoder_right_delta);
    }
#endif
}

float MotorPairMixer::getMotorOutput(size_t motorIndex) const
{
    return motorIndex == 0 ? _power_left : _power_right;
}

bool MotorPairMixer::canReportPosition(size_t motorIndex) const
{
    (void)motorIndex;
    return _motorPair.canReportPosition();
}

void MotorPairMixer::readAllEncoders()
{
    _motorPair.readAllEncoders();
}

void MotorPairMixer::readEncoder(size_t motorIndex)
{
    (void)motorIndex;
    _motorPair.readAllEncoders();
}

int32_t MotorPairMixer::getEncoder(size_t motorIndex) const
{
    return motorIndex == 0 ? _motorPair.getLeftEncoder() : _motorPair.getRightEncoder();
}

float MotorPairMixer::getStepsPerRevolution(size_t motorIndex) const
{
    (void)motorIndex;
    return _motorPair.getStepsPerRevolution();
}

void MotorPairMixer::resetAllEncoders()
{
    _motorPair.resetAllEncoders();
}

bool MotorPairMixer::canReportSpeed(size_t motorIndex) const
{
    (void)motorIndex;
    return _motorPair.canReportSpeed();
}

int32_t MotorPairMixer::getMotorRPM(size_t motorIndex) const
{
    return static_cast<int32_t>(DPStoRPM*getMotorSpeedDPS(motorIndex));
}

float MotorPairMixer::getMotorSpeedDPS(size_t motorIndex) const
{
    return motorIndex == 0 ? _motorPair.getLeftSpeed() : _motorPair.getRightSpeed();
}
