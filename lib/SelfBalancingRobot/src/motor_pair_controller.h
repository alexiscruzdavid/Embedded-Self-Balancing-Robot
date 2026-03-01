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
    MotorPairController(uint32_t taskIntervalMicroseconds, uint32_t outputToMotorsDenominator, MotorPairBase& motorPair, void* i2cMutex);
    MotorPairController(uint32_t taskIntervalMicroseconds, uint32_t outputToMotorsDenominator, MotorPairBase& motorPair) :
        MotorPairController(taskIntervalMicroseconds, outputToMotorsDenominator, motorPair, nullptr) {}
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
        uint32_t tickCount;
        float throttleStick;
        float rollStickDegrees;
        float pitchStickDegrees;
        float yawStickDPS;
        control_mode_e controlMode;
    };
    struct vehicle_t {
        float maxMotorRPM;
        float wheelDiameterMM;
        float wheelTrackMM;
        float pitchBalanceAngleDegrees;
        float motorSwitchOffAngleDegrees;
        float encoderStepsPerRevolution;
    };
    typedef std::array<pid_constants_t, PID_COUNT> pidf_array_t;
    typedef std::array<PIDF_uint16_t, PID_COUNT> pidf_uint16_array_t;
private:
    MotorPairController(uint32_t taskIntervalMicroseconds, uint32_t outputToMotorsDenominator, MotorPairBase& motorPair, void* i2cMutex, const vehicle_t& vehicle);
public:
    static MotorPairBase& allocateMotors();

    bool motorsIsOn() const;
    void motorsSwitchOff();
    void motorsSwitchOn();

    virtual uint32_t get_output_power_time_microseconds() const override;

    inline control_mode_e getControlMode() const { return _controlMode; }
    void setControlMode(control_mode_e controlMode);

    const std::string& get_pid_Name(pid_index_e pid_index) const;

    inline const PidController& get_pid(pid_index_e pid_index) const { return _PIDS[pid_index]; }
    inline const pid_constants_t get_pid_Constants(pid_index_e pid_index) const { return _PIDS[pid_index].get_pid(); }

    void set_pid_Constants(const pidf_uint16_array_t& pids);
    inline void set_pid_Constants(pid_index_e pid_index, const pid_constants_t& pid) { _PIDS[pid_index].set_pid(pid); }
    void set_pid_Constants(pid_index_e pid_index, const PIDF_uint16_t& pid16);

    virtual PIDF_uint16_t get_pid_msp(size_t index) const override;
    void set_pid_P_MSP(pid_index_e pid_index, uint16_t kp);
    void set_pid_PD_MSP(pid_index_e pid_index, uint16_t kp); // Set P and change D to preserve P/D ratio
    void set_pid_I_MSP(pid_index_e pid_index, uint16_t ki);
    void set_pid_D_MSP(pid_index_e pid_index, uint16_t kd);
    void set_pid_S_MSP(pid_index_e pid_index, uint16_t ks);
    void set_pid_K_MSP(pid_index_e pid_index, uint16_t kk);

    float get_pid_setpoint(size_t pid_index) const override { return _PIDS[pid_index].get_setpoint(); }
    void set_pid_setpoint(size_t pid_index, float setpoint) { _PIDS[pid_index].set_setpoint(setpoint); }

    void resetIntegrals() { for (auto& pid : _PIDS) { pid.reset_integral(); } }

    std::string getBalanceAngleName() const;
    inline float getPitchBalanceAngleDegrees() const { return _pitchBalanceAngleDegrees; }
    inline void setPitchBalanceAngleDegrees(float pitchBalanceAngleDegrees) { _pitchBalanceAngleDegrees = pitchBalanceAngleDegrees; }

    motor_pair_controller_telemetry_t getTelemetryData() const;
    const MotorPairMixer& getMotorMixer() const { return _motorMixer; }
    MotorPairMixer& getMotorMixerMutable() { return _motorMixer; }

    void motorsResetAllEncoders();
public:
    void updateSetpoints(const controls_t& controls);
    void updateMotorSpeedEstimates(float deltaT);
    virtual void update_outputs_using_pids(const ahrs_data_t& ahrsData, AhrsMessageQueue& ahrs_message_queue, MotorMixerMessageQueue& motor_mixer_message_queue, Debug& debug) override;
private:
    void updatePositionOutputs(float deltaT);
private:
    MotorPairMixer _motorMixer;
    const uint32_t _outputToMotorsDenominator;
    uint32_t _taskSignalledCount {0};
    control_mode_e _controlMode {CONTROL_MODE_SERIAL_PIDS};

    // throttle stick scaled to the range [-1,0, 1.0]
    float _throttleStick {0};
    float _yawStickMultiplier {1.0F};

    int32_t _encoder_left {0}; //!< value read from left motor encoder, raw
    int32_t _encoder_right {0}; //!< value read from right motor encoder, raw
    int32_t _encoder_leftPrevious {0};
    int32_t _encoder_rightPrevious {0};
    int32_t _encoder_left_delta {0}; //!< difference between current left motor encoder value and previous value, raw
    int32_t _encoder_right_delta {0}; //!< difference between current right motor encoder value and previous value, raw

    float _speed_left_dps {0.0F}; //!< rotation speed of left motor, degrees per second
    float _speed_right_dps {0.0F}; //!< rotation speed of right motor, degrees per second
    float _speedDPS {0.0F}; //<!< filtered average of left and right motor speeds
    FilterMovingAverage<4> _speedMovingAverageFilter;
    PowerTransferFilter1 _speedFilter;

    const float _motor_max_speed_dps;
    const float _motor_max_speed_dps_reciprocal;
    const float _motorPairStepsPerRevolution; //!< Local copy of the value of _motors->getStepsPerRevolution().

    float _positionSetpointDegrees {0.0F}; //!< Position setpoint for CONTROL_MODE_POSITION
    float _positionDegrees {0.0F}; //!< Position for CONTROL_MODE_POSITION
    float _positionDegreesPrevious {0.0F}; //!< Previous position for CONTROL_MODE_POSITION

    float _pitchBalanceAngleDegrees {0.0F};
    PowerTransferFilter2  _pitchAngleDTermFilter {};

    std::array<float, OUTPUT_COUNT> _outputs {};
    std::array<PidController, PID_COUNT> _PIDS {};
    static constexpr pid_constants_t _scaleFactors = { 0.0003F, 0.025F, 0.000005F, 0.01F, 0.01F };
};
