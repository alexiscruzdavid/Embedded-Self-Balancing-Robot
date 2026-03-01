#include "motor_pair_base.h"
#include "motor_pair_controller.h"
#include <ahrs.h>


class MotorPairTest final : public MotorPairBase {
public:
    MotorPairTest();
// NOLINTBEGIN(cppcoreguidelines-explicit-virtual-functions,hicpp-use-override,modernize-use-override)
    virtual void setPower(float leftPower, float rightPower) override;
private:
// NOLINTEND(cppcoreguidelines-explicit-virtual-functions,hicpp-use-override,modernize-use-override)
};

MotorPairTest::MotorPairTest() : // NOLINT(hicpp-use-equals-default, modernize-use-equals-default)
    MotorPairBase(0, CANNOT_REPORT_SPEED)
    {}

void MotorPairTest::setPower(float leftPower, float rightPower)
{
    (void)leftPower;
    (void)rightPower;
}

const MotorPairController::vehicle_t gVehicle = {
    .maxMotorRPM                = 200.0F, // this is an estimate of max RPM under load
    .wheelDiameterMM            = 45.0F,
    .wheelTrackMM               = 75.0F,
    .pitchBalanceAngleDegrees   = -2.5F,
    .motorSwitchOffAngleDegrees = 70.0F,
    .encoderStepsPerRevolution  = 420.0F
};
//constexpr pid_constants_t pitchPID_Default                       { 0.0240F,  0.0F,    0.00020F, 0.0F };
//constexpr pid_constants_t yawRatePID_Default                     { 0.0F,     0.0F,    0.0F,     1.00F };
//constexpr pid_constants_t speedPID_DefaultSerial                 { 0.020F,   0.0F,    0.0F,     0.0F };
//constexpr pid_constants_t speedPID_DefaultParallel               { 0.010F,   0.0F,    0.0F,     0.0F };

constexpr MotorPairController::pidf_array_t gDefaultPIDs {{
    { 0.0F,     0.0F,   0.0F,       0.1F, 0.0F },     // ROLL_ANGLE_DEGREES=0,
    { 0.0300F,  0.0F,   0.00020F,   0.1F, 0.0F },     // PITCH_ANGLE_DEGREES
    { 0.0F,     0.0F,   0.0F,       1.0F, 0.0F },     // YAW_RATE_DPS
    { 0.0F,     0.0F,   0.0F,       0.0F, 0.0F },     // SPEED_SERIAL_DPS
    { 0.030F,   0.0F,   0.0F,       0.0F, 0.0F },     // SPEED_PARALLEL_DPS
    { 0.0F,     0.0F,   0.0F,       0.0F, 0.0F }      // POSITION_DEGREES
}};

constexpr MotorPairController::pidf_array_t gScaleFactors {{
    { 0.0001F,  0.001F, 0.000002F,  0.01F, 0.01F },    // ROLL_ANGLE_DEGREES=0,
    { 0.0002F,  0.001F, 0.000002F,  0.01F, 0.01F },    // PITCH_ANGLE_DEGREES
    { 0.01F,    0.01F,  0.01F,      0.01F, 0.01F },    // YAW_RATE_DPS
    { 0.01F,    0.01F,  0.00001F,   0.01F, 0.01F },    // SPEED_SERIAL_DPS
    { 0.001F,   0.01F,  0.0001F,    0.01F, 0.01F },    // SPEED_PARALLEL_DPS
    { 0.10F,    0.01F,  0.001F,     0.01F, 0.01F }     // POSITION_DEGREES
}};


MotorPairBase& MotorPairController::allocateMotors()
{
    // Statically allocate the MotorPair object
    static MotorPairTest motorPair; // NOLINT(misc-const-correctness) false positive
    return motorPair;
}

/*!
Constructor. Sets member data.
*/
MotorPairController::MotorPairController(uint32_t taskIntervalMicroseconds, uint32_t outputToMotorsDenominator, MotorPairBase& motorPair, void* i2cMutex) :
    VehicleControllerBase(SELF_BALANCING_ROBOT, PID_COUNT, taskIntervalMicroseconds),
    _motorMixer(motorPair),
    _outputToMotorsDenominator(outputToMotorsDenominator),
    _motor_max_speed_dps(gVehicle.maxMotorRPM * 360 / 60),
    _motor_max_speed_dps_reciprocal(1.0F / _motor_max_speed_dps),
    _motorPairStepsPerRevolution(motorPair.getStepsPerRevolution()),
    _pitchBalanceAngleDegrees(gVehicle.pitchBalanceAngleDegrees)
{
    (void)i2cMutex;

    _motorMixer.setMotorSwitchOffAngleDegrees(gVehicle.motorSwitchOffAngleDegrees);

    for (size_t ii = PID_BEGIN; ii < PID_COUNT; ++ii) {
        _PIDS[ii].set_pid(gDefaultPIDs[ii]);
    }

    _PIDS[PITCH_ANGLE_DEGREES].set_integral_max(1.0F);
    _PIDS[PITCH_ANGLE_DEGREES].set_output_saturation_value(1.0F);

    _PIDS[SPEED_SERIAL_DPS].set_integral_max(1.0F);
    _PIDS[SPEED_PARALLEL_DPS].set_integral_max(1.0F);


    // copy of motor_max_speed_dps for telemetry, so telemetry viewer can scale motor speed

    const float yawRateDPS_AtMaxPower = _motor_max_speed_dps * gVehicle.wheelDiameterMM / gVehicle.wheelTrackMM; // =7200 *45/75 = 4320 DPS, this is insanely fast
    static constexpr float maxDesiredYawRateDPS {720.0F};
    _yawStickMultiplier = maxDesiredYawRateDPS / yawRateDPS_AtMaxPower;
}
