#include "ahrs_message_queue.h"
#include "cockpit.h"
#include "motor_pair_base.h"
#include "motor_pair_controller.h"

#include <ahrs.h>
#include <blackbox.h>
#include <motor_mixer_message_queue.h>
#include <time_microseconds.h>


static const std::array<std::string, MotorPairController::PID_COUNT> PID_NAMES = {
    "ROLL_ANGLE",
    "PITCH_ANGLE",
    "YAW_RATE",
    "SPEED_SERIAL",
    "SPEED_PARALLEL",
    "POSITION"
};

const std::string& MotorPairController::get_pid_Name(pid_index_e pid_index) const
{
    return PID_NAMES[pid_index];
}

std::string MotorPairController::getBalanceAngleName() const
{
    return "BALANCE_ANGLE";
}

void MotorPairController::motorsResetAllEncoders()
{
    _motorMixer.resetAllEncoders();
}

void MotorPairController::set_pid_Constants(const pidf_uint16_array_t& pids)
{
    for (size_t ii = PID_BEGIN; ii < PID_COUNT; ++ii) {
        const auto pid_index = static_cast<pid_index_e>(ii);
        set_pid_Constants(pid_index, pids[pid_index]);
    }
}

/*!
Set the P, I, D, F, and S values for the PID with index pid_index.
*/
void MotorPairController::set_pid_Constants(pid_index_e pid_index, const PIDF_uint16_t& pid16)
{
    set_pid_P_MSP(pid_index, pid16.kp);
    set_pid_I_MSP(pid_index, pid16.ki);
    set_pid_D_MSP(pid_index, pid16.kd);
    set_pid_S_MSP(pid_index, pid16.ks);
    set_pid_K_MSP(pid_index, pid16.kk);
}

void MotorPairController::set_pid_P_MSP(pid_index_e pid_index, uint16_t kp)
{
    _PIDS[pid_index].set_p(kp * _scaleFactors.kp);
}

void MotorPairController::set_pid_PD_MSP(pid_index_e pid_index, uint16_t kp)
{
    const PidController pid = get_pid(pid_index);
    const float ratio = pid.get_d() / pid.get_p();
    set_pid_P_MSP(pid_index, kp);
    set_pid_D_MSP(pid_index, static_cast<uint16_t>(static_cast<float>(kp)*ratio));
}

void MotorPairController::set_pid_I_MSP(pid_index_e pid_index, uint16_t ki)
{
    _PIDS[pid_index].set_i(ki * _scaleFactors.ki);
}

void MotorPairController::set_pid_D_MSP(pid_index_e pid_index, uint16_t kd)
{
    _PIDS[pid_index].set_d(kd * _scaleFactors.kd);
}

void MotorPairController::set_pid_S_MSP(pid_index_e pid_index, uint16_t ks)
{
    _PIDS[pid_index].set_s(ks * _scaleFactors.ks);
}

void MotorPairController::set_pid_K_MSP(pid_index_e pid_index, uint16_t kk)
{
    _PIDS[pid_index].set_k(kk * _scaleFactors.kk);
}

VehicleControllerBase::PIDF_uint16_t MotorPairController::get_pid_msp(size_t index) const
{
    assert(index < PID_COUNT);

    const auto pid_index = static_cast<pid_index_e>(index);
    const PIDF_uint16_t ret = {
        .kp = static_cast<uint16_t>(_PIDS[pid_index].get_p() / _scaleFactors.kp),
        .ki = static_cast<uint16_t>(_PIDS[pid_index].get_i() / _scaleFactors.ki),
        .kd = static_cast<uint16_t>(_PIDS[pid_index].get_d() / _scaleFactors.kd),
        .ks = static_cast<uint16_t>(_PIDS[pid_index].get_s() / _scaleFactors.ks),
        .kk = static_cast<uint16_t>(_PIDS[pid_index].get_k() / _scaleFactors.kk),
    };
    return ret;
}

uint32_t MotorPairController::get_output_power_time_microseconds() const
{
    return _motorMixer.get_output_power_time_microseconds();
}

/*!
Return he MPC telemetry data.

The telemetry data is shared between this task (the MPC task) and the MAIN_LOOP_TASK, however it is deliberately not protected by a mutex.
This is because:
1. Only this task writes to the telemetry object. The main task only reads it (for display and to send to the backchannel).
2. The only inconsistency that can occur is that the main task might use a partially updated telemetry object, however this is not a problem because
   all the member data are continuous, and so a partially updated object is still meaningful to display.
3. The overhead of a mutex is thus avoided.
*/
motor_pair_controller_telemetry_t MotorPairController::getTelemetryData() const
{
    motor_pair_controller_telemetry_t telemetry;

    const pid_error_t pitch_error = _PIDS[PITCH_ANGLE_DEGREES].get_error();
    telemetry.pitch_error = { pitch_error.p, pitch_error.i, pitch_error.d, pitch_error.s, pitch_error.k };

    const pid_error_t speed_error = _PIDS[_controlMode == CONTROL_MODE_SERIAL_PIDS ? SPEED_SERIAL_DPS : SPEED_PARALLEL_DPS].get_error();
    telemetry.speed_error = { speed_error.p, speed_error.i, speed_error.d, speed_error.s, speed_error.k };

    const pid_error_t position_error = _PIDS[POSITION_DEGREES].get_error();
    telemetry.position_error = { position_error.p, position_error.i, position_error.d, position_error.s, position_error.k };

    telemetry.pitch_angle_output = _outputs[OUTPUT_PITCH_ANGLE_DEGREES];
    telemetry.speed_output = _outputs[OUTPUT_SPEED_DPS];
    telemetry.position_output = _outputs[OUTPUT_POSITION_DEGREES];
    telemetry.yaw_rate_output = _outputs[OUTPUT_YAW_RATE_DPS];

    telemetry.power_left = _motorMixer.getMotorOutput(MOTOR_LEFT);
    telemetry.power_right = _motorMixer.getMotorOutput(MOTOR_RIGHT);

    telemetry.encoder_left = _encoder_left;
    telemetry.encoder_right = _encoder_right;
    telemetry.encoder_left_delta = static_cast<int16_t>(_encoder_left_delta);
    telemetry.encoder_right_delta = static_cast<int16_t>(_encoder_right_delta);

    telemetry.speed_left_dps = _speed_left_dps;
    telemetry.speed_right_dps = _speed_right_dps;
    telemetry.speed_dps_Filtered = _speedDPS;
    // copy of motor_max_speed_dps, so telemetry viewer can scale motor speed
    telemetry.motor_max_speed_dps = _motor_max_speed_dps;

    return telemetry;
}

bool MotorPairController::motorsIsOn() const
{
    return _motorMixer.motorsIsOn();
}

void MotorPairController::motorsSwitchOff()
{
    _motorMixer.motorsSwitchOff();
    // Switch of PID integration when the motors are switched off, so we don't get integral windup.
    for (auto pid : _PIDS) {
        pid.switch_integration_off();
    }
}

void MotorPairController::motorsSwitchOn()
{
    // reset the PID integrals when we switch the motors on, so they don't start with residual I-term windup
    resetIntegrals();
    // don't allow motors to be switched on if the sensor fusion has not initialized
    if (!_sensor_fusion_filter_is_initializing) {
        _motorMixer.motorsSwitchOn();
        // and switch PID integration back on
        for (auto pid : _PIDS) {
            pid.switch_integration_on();
        }
    }
}

void MotorPairController::setControlMode(control_mode_e controlMode)
{
    _controlMode = controlMode; resetIntegrals();
}

/*!
Use the new joystick values from the receiver to update the PID setpoints
using the ENU (East-North-Up) coordinate convention.

NOTE: this function is called form `updateControlValues` in the ReceiverTask loop() function,
 as a result of receiving new values from the receiver.
How often it is called depends on the type of transmitter and receiver the user has,
but is typically at intervals of between 5 milliseconds and 40 milliseconds (ie 200Hz to 25Hz).
In particular it runs much less frequently than `update_outputs_using_pids` which typically runs at 1000Hz to 8000Hz.
*/
void MotorPairController::updateSetpoints(const controls_t& controls)
{
    setControlMode(controls.controlMode);

    _throttleStick = controls.throttleStick;

    // Set the SPEED PIDs from the THROTTLE stick
    _PIDS[SPEED_SERIAL_DPS].set_setpoint(controls.throttleStick);
    _PIDS[SPEED_PARALLEL_DPS].set_setpoint(controls.throttleStick);

    // MotorPairController uses ENU coordinate convention

    // Pushing the ROLL stick to the right gives a positive value of rollStick and we want this to be left side up.
    // For ENU left side up is positive roll, so sign of setpoint is same sign as rollStick.
    // So sign of _rollStick is left unchanged.
    _PIDS[ROLL_ANGLE_DEGREES].set_setpoint(controls.rollStickDegrees);

    // Pushing the PITCH stick forward gives a positive value of pitchStick and we want this to be nose down.
    // For ENU nose down is positive pitch, so sign of setpoint is same sign as pitchStick.
    // So sign of _pitchStick is left unchanged.
    _PIDS[PITCH_ANGLE_DEGREES].set_setpoint(controls.pitchStickDegrees);

    // Pushing the YAW stick to the right gives a positive value of yawStick and we want this to be nose right.
    // For ENU nose left is positive yaw, so sign of setpoint is same as sign of yawStick.
    // So sign of _yawStick is negated
    _PIDS[YAW_RATE_DPS].set_setpoint(-controls.yawStickDPS * _yawStickMultiplier); // limit yaw rate to sensible range.
}

/*!
If new stick values are available then update the setpoint using the stick values, using the ENU coordinate convention.
*/
void MotorPairController::updateMotorSpeedEstimates(float deltaT)
{
#if defined(MOTORS_HAVE_ENCODERS)
    _motorMixer.readAllEncoders();

    _encoder_left = _motorMixer.getEncoder(MOTOR_LEFT);
    _encoder_left_delta = _encoder_left - _encoder_leftPrevious;
    _encoder_leftPrevious = _encoder_left;

    _encoder_right = _motorMixer.getEncoder(MOTOR_RIGHT);
    _encoder_right_delta = _encoder_right - _encoder_rightPrevious;
    _encoder_rightPrevious = _encoder_right;

    if (_motorMixer.canReportSpeed()) {
        _speed_left_dps = _motorMixer.getMotorSpeedDPS(MOTOR_LEFT);
        _speed_right_dps = _motorMixer.getMotorSpeedDPS(MOTOR_RIGHT);
        _speedDPS = (_speed_left_dps + _speed_right_dps) * 0.5F;
    } else {
        // The motor mixer cannot report speed directly, so estimate it using the encoder values.
        // For reference, at 420 steps per revolution, with a 100Hz (10ms) update rate,
        // 1 step per update gives a speed of (360 * 1/420) * 100 = 85 DPS (degrees per second)
        // With a 200Hz (5ms) update rate that is 170 DPS.
        const float speedMultiplier = 360.0F / (_motorPairStepsPerRevolution * deltaT);
        _speed_left_dps = static_cast<float>(_encoder_left_delta) * speedMultiplier;
        _speed_right_dps = static_cast<float>(_encoder_right_delta) * speedMultiplier;
        float speedDPS = (_speed_left_dps + _speed_right_dps) * 0.5F; // NOLINT(misc-const-correctness) false positive

        // Encoders have discrete output and so are subject to digital noise
        // At a speed of 60rpm or 1rps with a 420 steps per revolution we have 420 steps per second,
        // If the MPC task is running at 100Hz, that is four steps per iteration, so an error of 1 step is 25%
        // If the MPC task is running at 200Hz, that is two steps per iteration, so an error of 1 step is 50%
        // So we average over 4 iterations to reduce this digital noise.
        speedDPS = _speedMovingAverageFilter.filter(speedDPS);
        // Additionally apply IIR filter.
        _speedDPS = _speedFilter.filter(speedDPS);

        //static float motorSpeed {0.0F};
        //static constexpr float motorSpeedWeighting {0.8F};
        //motorSpeed = motorSpeedWeighting * _motorSpeed + (1.0F - motorSpeedWeighting) * (_encoder_left_delta + _encoder_right_delta);
        //motorSpeed = motorSpeedWeighting * motorSpeed + (1.0F - motorSpeedWeighting) * speedDPS;
        //_speedDPS = motorSpeed;
    }
#else
    (void)deltaT;
    // no encoders, so estimate speed from power output
    _speedDPS =  _motor_max_speed_dps * MotorPairBase::clip((_motorMixer.getMotorOutput(MOTOR_LEFT) + _motorMixer.getMotorOutput(MOTOR_LEFT)) * 0.5F, -1.0F, 1.0F);
#endif
}

/*!
Gimbal lock occurs when the X-axis of the IMU points straight up or straight down.
Gimbal lock effects are significant when the X-axis angle is above +/-85 degrees.
We want to be able to work with tilt angles in excess of this (eg when recovering from a fall, or when starting up from a lying down position),
so we cannot point the X-axis in the direction of motion.

So we point the X-axis to the left and the Y axis forward, keeping the Z-axis pointing up.
This means pitch is about the Y-axis and roll about the X-axis (normally pitch is about X-axis and roll is about the Y-axis),
so we need to convert the values returned by calculate_pitch_degrees() and calculate_roll_degrees().
*/
void MotorPairController::update_outputs_using_pids(const ahrs_data_t& ahrsData, AhrsMessageQueue& ahrs_message_queue, MotorMixerMessageQueue& motor_mixer_message_queue, Debug& debug)
{
    (void)debug;

#if defined(USE_BLACKBOX)
    ahrs_message_queue.SEND(imuDataNED);
#endif


    ahrs_message_queue.SEND_AHRS_DATA(ahrsData);
    // AHRS orientation assumes (as is conventional) that pitch is around the X-axis, so convert.
    const float pitchAngleDegreesRaw = -ahrsData.orientation.calculate_roll_degrees();
    _motorMixer.setPitchAngleDegreesRaw(pitchAngleDegreesRaw); // the mixer will switch off the motors if the pitch angle exceeds the maximum pitch angle

    // calculate _outputs[OUTPUT_SPEED_DPS] and setpoints according to the control mode.
    // _speedDPS * _motor_max_speed_dps_reciprocal is in range [-1.0, 1.0]
    if (_controlMode == CONTROL_MODE_PARALLEL_PIDS) {
        _outputs[OUTPUT_SPEED_DPS] = -_PIDS[SPEED_PARALLEL_DPS].update(_speedDPS * _motor_max_speed_dps_reciprocal, ahrsData.delta_t);
    } else if (_controlMode == CONTROL_MODE_SERIAL_PIDS) {
        const float speedOutput = _PIDS[SPEED_SERIAL_DPS].update(_speedDPS * _motor_max_speed_dps_reciprocal, ahrsData.delta_t);
        // feed the speed update back into the pitchAngle PID and set _outputs[OUTPUT_SPEED_DPS] to zero
        _PIDS[PITCH_ANGLE_DEGREES].set_setpoint(speedOutput);
        _outputs[OUTPUT_SPEED_DPS] = 0.0F;
    } else if (_controlMode == CONTROL_MODE_POSITION) {
        updatePositionOutputs(ahrsData.delta_t);
    }

    // calculate _outputs[PITCH_ANGLE_DEGREES]
    const float pitchAngleDegrees = pitchAngleDegreesRaw - _pitchBalanceAngleDegrees;
    const float pitchAngleDegreesDelta = pitchAngleDegrees - _PIDS[PITCH_ANGLE_DEGREES].get_previous_measurement();
    // Use the filtered value of pitchAngleDegreesDelta as input into the PID update.
    // This is beneficial because the DTerm is especially susceptible to noise (since it is the derivative of a noisy value).
    const float pitchAngleFilteredDTerm = _pitchAngleDTermFilter.filter(pitchAngleDegreesDelta);
    _outputs[PITCH_ANGLE_DEGREES] = -_PIDS[PITCH_ANGLE_DEGREES].update_delta(pitchAngleDegrees, pitchAngleFilteredDTerm, ahrsData.delta_t);

    // calculate _outputs[YAW_RATE_DPS]
    const float yawRateDPS = -ahrsData.acc_gyro_rps.gyro_rps.z * Quaternion::RADIANS_TO_DEGREES;
    _outputs[YAW_RATE_DPS] = _PIDS[YAW_RATE_DPS].update(yawRateDPS, ahrsData.delta_t);

    const motor_mixer_message_queue_item_t outputs {
        .throttle = _outputs[OUTPUT_SPEED_DPS],
        .roll_dps   = _outputs[ROLL_ANGLE_DEGREES],
        .pitch_dps  = _outputs[PITCH_ANGLE_DEGREES],
        .yaw_dps = _outputs[YAW_RATE_DPS]
    };
    motor_mixer_message_queue.SIGNAL(outputs);
}

/*!
Calculate _outputs[SPEED_DPS] using a position PID controller.
*/
void MotorPairController::updatePositionOutputs(float deltaT)
{
    // NOTE: THIS IS EXPERIMENTAL AND NOT YET FULLY IMPLEMENTED
#if defined(MOTORS_HAVE_ENCODERS)
    _positionDegrees = static_cast<float>(_encoder_left + _encoder_right) * 360.0F / (2.0F * _motorPairStepsPerRevolution);
#if false
    // experimental calculation of position using complementary filter of position from encoders and position estimated from integrating power output
    const float distanceDegrees = _positionDegrees - _positionDegreesPrevious;
    _positionDegreesPrevious = _positionDegrees;
    static constexpr float alpha = 0.9F;
    const float speedEstimate = MotorPairBase::clip((_motorMixer.getPowerLeft() + _motorMixer.getPowerRight()) * 0.5F, -1.0F, 1.0F) * _motor_max_speed_dps;
    _positionDegrees += alpha*distanceDegrees + (1.0F - alpha)*speedEstimate*deltaT;
#endif
#else
    _positionDegrees += _speedDPS * deltaT;
#endif
    // scale the throttleStick value to get desired speed
    const float desiredSpeedDPS = _throttleStick * _motor_max_speed_dps;
    _positionSetpointDegrees += desiredSpeedDPS * deltaT;
    _PIDS[POSITION_DEGREES].set_setpoint(_positionSetpointDegrees);
    const float updatePositionDegreesPrevious = _outputs[OUTPUT_POSITION_DEGREES];
    _outputs[OUTPUT_POSITION_DEGREES] = _PIDS[POSITION_DEGREES].update(_positionDegrees, deltaT);
    _outputs[OUTPUT_SPEED_DPS] = (_outputs[OUTPUT_POSITION_DEGREES] - updatePositionDegreesPrevious) / deltaT;
}

/*!
Task loop for the MotorPairController. Uses PID controllers to update the motor pair.

Setpoints are provided by the receiver(joystick), and inputs(process variables) come from the AHRS and the motor encoders.

There are three PIDs, a pitch PID, a speed PID, and a yawRate PID.
*/
/*!
Called from within the VehicleControllerTask when signalled that output data is available.
*/
#if false
void MotorPairController::output_to_mixer(float deltaT, uint32_t tickCount, const VehicleControllerMessageQueue::queue_item_t& queueItem)
{
    ++_taskSignalledCount;
    if (_taskSignalledCount < _outputToMotorsDenominator) {
        return;
    }
    _taskSignalledCount = 0;

    updateMotorSpeedEstimates(deltaT);
    MotorPairMixer::commands_t commands = { // NOLINT(misc-const-correctness)
        .throttle = queueItem.throttle,
        .roll   = queueItem.roll,
        .pitch  = queueItem.pitch,
        .yaw    = queueItem.yaw
    };

    _motorMixer.outputToMotors(commands, deltaT, tickCount);
}
#endif