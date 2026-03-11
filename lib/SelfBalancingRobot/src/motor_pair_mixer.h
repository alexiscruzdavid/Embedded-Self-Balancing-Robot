#pragma once

#include <filters.h>
#include <motor_mixer_interface.h>

class Debug;
class MotorPairBase;
class RpmFilters;
struct motor_mixer_message_queue_item_t;


/*!
The Motor_mixer takes the outputs from the MotorPairController and "mixes" the values, to set the appropriate power for each motor.
*/
class MotorMixerBase : public MotorMixerInterface {
public:
    static constexpr float _rpm_TO_DPS { 360.0F / 60.0F };
    static constexpr float DPS_TO__rpm { 60.0F / 360.0F };
public:
    bool motors_is_on() const { return _motors_is_on; }
    void motors_switch_on() { _motors_is_on = true; }
    void motors_switch_off() { _motors_is_on = false; }
    bool motors_is_disabled() const { return _motors_is_disabled; }
    float get_throttle_command() const { return _throttle_command; } // for blackbox recording
protected:
    float _throttle_command {0.0F}; //!< used for blackbox recording
    bool _motors_is_on {false};
    bool _motors_is_disabled {false};
    bool _motorsIsReversed {false}; //!< reversed motors typically used to flip multi-rotor after a crash
};

class MotorPairMixer : public MotorMixerBase {
public:
    enum { MOTOR_LEFT = 0, MOTOR_RIGHT = 1, MOTOR_COUNT = 2, SERVO_COUNT = 0 };
public:
    explicit MotorPairMixer(MotorPairBase& motor_pair) :
        _motor_pair(motor_pair) {}
public:

    virtual void output_to_motors(const motor_mixer_message_queue_item_t& queue_item, RpmFilters* rpm_filters, float delta_t, uint32_t tick_count, Debug& debug) override;
    void output_to_motors(const motor_mixer_commands_t& commands, float delta_t, uint32_t tick_count);
    float get_motor_output(size_t motor_index) const;

    bool can_report_position(size_t motor_index) const;
    void reset_all_encoders();
    void read_all_encoders();
    void read_encoder(size_t motor_index);
    int32_t get_encoder(size_t motor_index) const;
    float get_steps_per_revolution(size_t motor_index) const;

    bool can_report_speed(size_t motor_index) const;
    bool can_report_speed() const { return (can_report_speed(MOTOR_LEFT) && can_report_speed(MOTOR_RIGHT)); }
    int32_t get_motor_rpm(size_t motor_index) const;
    float get_motor_speed_dps(size_t motor_index) const;

    inline uint32_t get_output_power_time_microseconds() const { return _output_power_time_microseconds; } //!< for telemetry
    inline void set_motor_switch_off_angle_degrees(float motor_switch_off_angle_degrees) { _motor_switch_off_angle_degrees = motor_switch_off_angle_degrees; }
    inline void set_pitch_angle_degrees_raw(float pitch_angle_degrees_raw) { _pitch_angle_degrees_raw = pitch_angle_degrees_raw; }
private:
    MotorPairBase& _motor_pair; //<! The Motor_mixer has a reference to the motor pair for output, ie setting the motor power.

    uint32_t _motor_switch_off_tick_count {0}; //<! For switch bounce protection
    float _power_left {0.0F};
    float _power_right {0.0F};
    uint32_t _output_power_time_microseconds {0}; //!< for instrumentation, time taken to set the motor pair power. Can be significant if motors controlled over I2C
    float _motor_switch_off_angle_degrees {70.0F}; //!< Pitch angle at which the motors switch off. So if the robot flips over it won't lie on its back with its motors spinning.
    float _pitch_angle_degrees_raw {}; //<! The pitch angle, compared with _motor_switch_off_angle_degrees to see if motors should switch off
    FilterMovingAverage<4> _power_left_filter;
    FilterMovingAverage<4> _power_right_filter;
};
