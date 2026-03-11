#pragma once

#include "motor_pair_mixer.h"
#include <cockpit_base.h>
#include <filters.h>
#include <pid_controller.h>
#include <string>
#include <sv_telemetry_data.h>
#include <vehicle_controller_base.h>


/*!
The MotorPairController uses the ENU (East North Up) coordinate convention, the same as used by ROS (Robot Operating System).
This is different from the NED (North East Down) convention commonly used by aircraft.

For ENU
positive pitch is nose down
positive roll is left side up
positive yaw is nose left

For NED
positive pitch is nose up
positive roll is left side up
positive yaw is nose right
*/
class MotorPairController : public VehicleControllerBase {
public:
    virtual ~MotorPairController() = default;
    MotorPairController(uint32_t task_interval_microseconds, uint32_t output_to_motors_denominator, MotorPairBase& motor_pair, void* i2c_mutex);
    MotorPairController(uint32_t task_interval_microseconds, uint32_t output_to_motors_denominator, MotorPairBase& motor_pair) :
        MotorPairController(task_interval_microseconds, output_to_motors_denominator, motor_pair, nullptr) {}
private:
    // MotorPairController is not copyable or moveable
    MotorPairController(const MotorPairController&) = delete;
    MotorPairController& operator=(const MotorPairController&) = delete;
    MotorPairController(MotorPairController&&) = delete;
    MotorPairController& operator=(MotorPairController&&) = delete;
public:
    enum { MOTOR_LEFT = MotorPairMixer::MOTOR_LEFT, MOTOR_RIGHT = MotorPairMixer::MOTOR_RIGHT };
    enum control_mode_e {
        CONTROL_MODE_SERIAL_PIDS, //!< Serial configuration for pitch and speed PIDs. Output from speed PID is added to the setpoint of the pitch PID.
        CONTROL_MODE_PARALLEL_PIDS, //!< Parallel configuration for pitch and speed PIDs. Pitch and speed are independently set.
        CONTROL_MODE_POSITION //!< The speed PID is used to set position rather than speed. Movement is obtained by incrementing position.
    };
    enum pid_index_e {
        ROLL_ANGLE_DEGREES=0, // allow possibility of roll control in future implementation
        PITCH_ANGLE_DEGREES=1,
        YAW_RATE_DPS=2,
        SPEED_SERIAL_DPS=3,
        SPEED_PARALLEL_DPS=4,
        POSITION_DEGREES=5,
        PID_COUNT=6,
        PID_BEGIN=0
    };
    enum output_index_e {
        OUTPUT_ROLL_ANGLE_DEGREES=0, // allow possibility of roll control in future implementation
        OUTPUT_PITCH_ANGLE_DEGREES=1,
        OUTPUT_YAW_RATE_DPS=2,
        OUTPUT_SPEED_DPS=3,
        OUTPUT_POSITION_DEGREES=4,
        OUTPUT_COUNT=5,
        OUTPUT_BEGIN=0
    };
    struct controls_t {
        uint32_t tick_count;
        float throttle_stick;
        float roll_stick_degrees;
        float pitch_stick_degrees;
        float yaw_stickDPS;
        control_mode_e control_mode;
    };
    struct vehicle_t {
        float max_motor_rpm;
        float wheel_diameter_mm;
        float wheel_track_mm;
        float pitch_balance_angle_degrees;
        float motor_switch_off_angle_degrees;
        float encoder_steps_per_revolution;
    };
    typedef std::array<pid_constants_t, PID_COUNT> pid_constants_array_t;
    typedef std::array<pid_constants_uint16_t, PID_COUNT> pid_constants_array16_t;
private:
    MotorPairController(uint32_t task_interval_microseconds, uint32_t output_to_motors_denominator, MotorPairBase& motor_pair, void* i2c_mutex, const vehicle_t& vehicle);
public:
    static MotorPairBase& allocate_motors();

    bool motors_is_on() const;
    void motors_switch_off();
    void motors_switch_on();

    virtual uint32_t get_output_power_time_microseconds() const override;

    inline control_mode_e get_control_mode() const { return _control_mode; }
    void set_control_mode(control_mode_e control_mode);

    const std::string& get_pid_Name(pid_index_e pid_index) const;

    inline const PidController& get_pid(pid_index_e pid_index) const { return _PIDS[pid_index]; }
    inline const pid_constants_t get_pid_constants(pid_index_e pid_index) const { return _PIDS[pid_index].get_pid(); }

    void set_pid_constants(const pid_constants_array_t& pids);
    inline void set_pid_constants(pid_index_e pid_index, const pid_constants_t& pid) { _PIDS[pid_index].set_pid(pid); }
    void set_pid_constants(pid_index_e pid_index, const pid_constants_uint16_t& pid16);

    virtual pid_constants_uint16_t get_pid_msp(size_t index) const override;
    void set_pid_P_MSP(pid_index_e pid_index, uint16_t kp);
    void set_pid_PD_MSP(pid_index_e pid_index, uint16_t kp); // Set P and change D to preserve P/D ratio
    void set_pid_I_MSP(pid_index_e pid_index, uint16_t ki);
    void set_pid_D_MSP(pid_index_e pid_index, uint16_t kd);
    void set_pid_S_MSP(pid_index_e pid_index, uint16_t ks);
    void set_pid_K_MSP(pid_index_e pid_index, uint16_t kk);

    virtual pid_error_t get_pid_error(size_t index) const override { (void)index; return pid_error_t{}; }

    float get_pid_setpoint(size_t pid_index) const override { return _PIDS[pid_index].get_setpoint(); }
    void set_pid_setpoint(size_t pid_index, float setpoint) { _PIDS[pid_index].set_setpoint(setpoint); }

    void reset_integrals() { for (auto& pid : _PIDS) { pid.reset_integral(); } }

    std::string get_balance_angle_name() const;
    inline float getPitch_balance_angle_degrees() const { return _pitch_balance_angle_degrees; }
    inline void setPitch_balance_angle_degrees(float pitch_balance_angle_degrees) { _pitch_balance_angle_degrees = pitch_balance_angle_degrees; }

    motor_pair_controller_telemetry_t get_telemetry_data() const;
    const MotorPairMixer& get_motor_mixer() const { return _motor_mixer; }
    MotorPairMixer& get_motor_mixer_mutable() { return _motor_mixer; }

    void motors_reset_all_encoders();
public:
    void update_setpoints(const controls_t& controls);
    void update_motor_speed_estimates(float delta_t);
    virtual void update_outputs_using_pids(const ahrs_data_t& ahrsData, AhrsMessageQueue& ahrs_message_queue, MotorMixerMessageQueue& motor_mixer_message_queue, Debug& debug) override;
private:
    void update_position_outputs(float delta_t);
private:
    MotorPairMixer _motor_mixer;
    const uint32_t _output_to_motors_denominator;
    uint32_t _task_signalled_count {0};
    control_mode_e _control_mode {CONTROL_MODE_SERIAL_PIDS};

    // throttle stick scaled to the range [-1,0, 1.0]
    float _throttle_stick {0};
    float _yaw_stick_multiplier {1.0F};

    int32_t _encoder_left {0}; //!< value read from left motor encoder, raw
    int32_t _encoder_right {0}; //!< value read from right motor encoder, raw
    int32_t _encoder_left_previous {0};
    int32_t _encoder_right_previous {0};
    int32_t _encoder_left_delta {0}; //!< difference between current left motor encoder value and previous value, raw
    int32_t _encoder_right_delta {0}; //!< difference between current right motor encoder value and previous value, raw

    float _speed_left_dps {0.0F}; //!< rotation speed of left motor, degrees per second
    float _speed_right_dps {0.0F}; //!< rotation speed of right motor, degrees per second
    float _speed_dps {0.0F}; //<!< filtered average of left and right motor speeds
    FilterMovingAverage<4> _speed_moving_average_filter;
    PowerTransferFilter1 _speed_filter;

    const float _motor_max_speed_dps;
    const float _motor_max_speed_dps_reciprocal;
    const float _motor_pair_steps_per_revolution; //!< Local copy of the value of _motors->get_steps_per_revolution().

    float _positionSetpoint_degrees {0.0F}; //!< Position setpoint for CONTROL_MODE_POSITION
    float _position_degrees {0.0F}; //!< Position for CONTROL_MODE_POSITION
    float _position_degrees_previous {0.0F}; //!< _previous position for CONTROL_MODE_POSITION

    float _pitch_balance_angle_degrees {0.0F};
    PowerTransferFilter2 _pitch_angle_dterm_filter {};

    std::array<float, OUTPUT_COUNT> _outputs {};
    std::array<PidController, PID_COUNT> _PIDS {};
    static constexpr pid_constants_t _scale_factors = { 0.0003F, 0.025F, 0.000005F, 0.01F, 0.01F };
};
