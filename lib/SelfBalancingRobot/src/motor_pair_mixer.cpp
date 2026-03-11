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
    output_to_motors(commands, delta_t, tick_count);
}

void MotorPairMixer::output_to_motors(const motor_mixer_commands_t& commands, float delta_t, uint32_t tick_count)
{
    (void)delta_t;
    _throttle_command = commands.throttle;

    // Disable the motors if the pitch_angle exceeds the switchOffAngle.
    // Don't switch on again for at least 2 seconds after robot falls over (ie don't switch on if it falls over and bounces back up again).
    static constexpr uint32_t robotDebounceIntervalMs = 2000;
    _motors_is_disabled = (fabsf(_pitch_angle_degrees_raw) >= _motor_switch_off_angle_degrees) || ((tick_count - _motor_switch_off_tick_count) < robotDebounceIntervalMs);

    if (_motors_is_on && !_motors_is_disabled) {
        _motor_switch_off_tick_count = 0; // reset the bounce prevention tickcount

        _power_left  = commands.pitch + commands.throttle - commands.yaw;
        _power_right = commands.pitch + commands.throttle + commands.yaw;

        // filter the power input into the motors so they run more smoothly.
        const float power_left_filtered = _power_left_filter.filter(_power_left);
        const float power_right_filtered = _power_right_filter.filter(_power_right);
        const time_us32_t time_microseconds_0 = time_us();
        _motor_pair.set_power(power_left_filtered, power_right_filtered);
        _output_power_time_microseconds = time_us() - time_microseconds_0; // for instrumentation
    } else {
        if (_motor_switch_off_tick_count == 0) { // the motors haven't already been switched off
            // Record the current tick_count so we can stop the motors turning back on if the robot bounces back up after it falls over.
            _motor_switch_off_tick_count = tick_count;
        }
        // Motors switched off, so set everything to zero, ready for motors to be switched on again.
        _motor_pair.set_power(0.0F, 0.0F);
        _output_power_time_microseconds = 0;
        _power_left  = 0.0F;
        _power_right = 0.0F;
        _power_left_filter.reset();
        _power_right_filter.reset();
    }
#if defined(SERIAL_OUTPUT)
    static int loopCount {0};
    ++loopCount;
    if (loopCount == 1) {
        loopCount = 0;

    //Serial.printf(">pitchPidErrorP:%8.2f, pidErrorI:%8.2f, pidErrorD:%8.2f, update:%8.2f\r\n",
    //    _pitchPID.get_error().P, _pitchPID.get_error().I, _pitchPID.get_error().D, _commands[PITCH_ANGLE_DEGREES]);

    //Serial.printf(">pitchSetpoint:%7.2f, pitch_angle_degrees:%6.2f, pitchOutput:%8.4f, speedSetpoint:%7.2f, speedOutput:%7.3f, speed_error:%7.3f\r\n",
    //   _pitchPID.get_setpoint(), _pitch_angle_degrees_raw, _commands[PITCH_ANGLE_DEGREES], _PIDS[SPEED_DPS].get_setpoint(), _commands[SPEED_DPS], _PIDS[SPEED_DPS].get_error().P/_PIDS[SPEED_DPS].getP());

    //Serial.printf(">pitchSetpoint:%7.2f, pitch_angle_degrees:%6.2f, pitchOutput:%8.4f, speedSetpoint:%7.2f, speedOutput:%7.3f\r\n",
    //   _pitchPID.get_setpoint(), _pitch_angle_degrees_raw, _commands[PITCH_ANGLE_DEGREES], _PIDS[SPEED_DPS].get_setpoint(), _commands[SPEED_DPS]);

    //Serial.printf(">pitch_angle_degrees:%6.2f, pitchOutput:%6.3f, speed_dps:%5.0F, speedOutput:%8.5f\r\n",
    //    _pitch_angle_degrees_raw, _commands[PITCH_ANGLE_DEGREES], _speed_dps, _commands[SPEED_DPS]);

    Serial.printf(">speed:%8.2f, setpoint:%8.2f, pidErrorP:%8.2f, update:%8.2f, eL:%d, eR:%d\r\n",
        _speed_dps, _PIDS[SPEED_DPS].get_setpoint(), _PIDS[SPEED_DPS].get_error().P, _commands[SPEED_DPS], _encoder_left_delta, _encoder_right_delta);
    }
#endif
}

float MotorPairMixer::get_motor_output(size_t motor_index) const
{
    return motor_index == 0 ? _power_left : _power_right;
}

bool MotorPairMixer::can_report_position(size_t motor_index) const
{
    (void)motor_index;
    return _motor_pair.can_report_position();
}

void MotorPairMixer::read_all_encoders()
{
    _motor_pair.read_all_encoders();
}

void MotorPairMixer::read_encoder(size_t motor_index)
{
    (void)motor_index;
    _motor_pair.read_all_encoders();
}

int32_t MotorPairMixer::get_encoder(size_t motor_index) const
{
    return motor_index == 0 ? _motor_pair.get_left_encoder() : _motor_pair.get_right_encoder();
}

float MotorPairMixer::get_steps_per_revolution(size_t motor_index) const
{
    (void)motor_index;
    return _motor_pair.get_steps_per_revolution();
}

void MotorPairMixer::reset_all_encoders()
{
    _motor_pair.reset_all_encoders();
}

bool MotorPairMixer::can_report_speed(size_t motor_index) const
{
    (void)motor_index;
    return _motor_pair.can_report_speed();
}

int32_t MotorPairMixer::get_motor_rpm(size_t motor_index) const
{
    return static_cast<int32_t>(DPS_TO__rpm*get_motor_speed_dps(motor_index));
}

float MotorPairMixer::get_motor_speed_dps(size_t motor_index) const
{
    return motor_index == 0 ? _motor_pair.get_Left_speed() : _motor_pair.get_right_speed();
}
