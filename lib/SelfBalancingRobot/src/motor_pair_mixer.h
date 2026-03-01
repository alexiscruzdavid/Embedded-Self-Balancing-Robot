#pragma once

#include <filters.h>
#include <motor_mixer_interface.h>

class Debug;
class MotorPairBase;
class RpmFilters;
struct motor_mixer_message_queue_item_t;


/*!
The MotorMixer takes the outputs from the MotorPairController and "mixes" the values, to set the appropriate power for each motor.
*/
class MotorMixerBase : public MotorMixerInterface {
public:
    static constexpr float RPMtoDPS { 360.0F / 60.0F };
    static constexpr float DPStoRPM { 60.0F / 360.0F };
public:
    bool motorsIsOn() const { return _motorsIsOn; }
    void motorsSwitchOn() { _motorsIsOn = true; }
    void motorsSwitchOff() { _motorsIsOn = false; }
    bool motorsIsDisabled() const { return _motorsIsDisabled; }
    float getThrottleCommand() const { return _throttleCommand; } // for blackbox recording
protected:
    float _throttleCommand {0.0F}; //!< used for blackbox recording
    bool _motorsIsOn {false};
    bool _motorsIsDisabled {false};
    bool _motorsIsReversed {false}; //!< reversed motors typically used to flip multi-rotor after a crash
};

class MotorPairMixer : public MotorMixerBase {
public:
    enum { MOTOR_LEFT = 0, MOTOR_RIGHT = 1, MOTOR_COUNT = 2, SERVO_COUNT = 0 };
public:
    explicit MotorPairMixer(MotorPairBase& motorPair) :
        _motorPair(motorPair) {}
public:

    virtual void output_to_motors(const motor_mixer_message_queue_item_t& queue_item, RpmFilters* rpm_filters, float delta_t, uint32_t tick_count, Debug& debug) override;
    void outputToMotors(const motor_mixer_commands_t& commands, float deltaT, uint32_t tickCount);
    float getMotorOutput(size_t motorIndex) const;

    bool canReportPosition(size_t motorIndex) const;
    void resetAllEncoders();
    void readAllEncoders();
    void readEncoder(size_t motorIndex);
    int32_t getEncoder(size_t motorIndex) const;
    float getStepsPerRevolution(size_t motorIndex) const;

    bool canReportSpeed(size_t motorIndex) const;
    bool canReportSpeed() const { return (canReportSpeed(MOTOR_LEFT) && canReportSpeed(MOTOR_RIGHT)); }
    int32_t getMotorRPM(size_t motorIndex) const;
    float getMotorSpeedDPS(size_t motorIndex) const;

    inline uint32_t get_output_power_time_microseconds() const { return _outputPowerTimeMicroseconds; } //!< for telemetry
    inline void setMotorSwitchOffAngleDegrees(float motorSwitchOffAngleDegrees) { _motorSwitchOffAngleDegrees = motorSwitchOffAngleDegrees; }
    inline void setPitchAngleDegreesRaw(float pitchAngleDegreesRaw) { _pitchAngleDegreesRaw = pitchAngleDegreesRaw; }
private:
    MotorPairBase& _motorPair; //<! The MotorMixer has a reference to the motor pair for output, ie setting the motor power.

    uint32_t _motorSwitchOffTickCount {0}; //<! For switch bounce protection
    float _power_left {0.0F};
    float _power_right {0.0F};
    uint32_t _outputPowerTimeMicroseconds {0}; //!< for instrumentation, time taken to set the motor pair power. Can be significant if motors controlled over I2C
    float _motorSwitchOffAngleDegrees {70.0F}; //!< Pitch angle at which the motors switch off. So if the robot flips over it won't lie on its back with its motors spinning.
    float _pitchAngleDegreesRaw {}; //<! The pitch angle, compared with _motorSwitchOffAngleDegrees to see if motors should switch off
    FilterMovingAverage<4> _power_leftFilter;
    FilterMovingAverage<4> _power_rightFilter;
};
