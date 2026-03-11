#include "motor_pair_base.h"
#include "motor_pair_controller.h"
#include <ahrs.h>


// NOLINTBEGIN(cppcoreguidelines-explicit-virtual-functions,hicpp-use-equals-default,hicpp-use-override,modernize-use-equals-default,modernize-use-override,misc-const-correctness)
class MotorPairTest final : public MotorPairBase {
public:
    MotorPairTest();
    virtual void set_power(float left_power, float right_power) override;
};

MotorPairTest::MotorPairTest() :
    MotorPairBase(0, CANNOT_REPORT_SPEED)
    {}

void MotorPairTest::set_power(float left_power, float right_power)
{
    (void)left_power;
    (void)right_power;
}

const MotorPairController::vehicle_t gVehicle = {
    .max_motor_rpm                = 200.0F, // this is an estimate of max _rpm under load
    .wheel_diameter_mm            = 45.0F,
    .wheel_track_mm               = 75.0F,
    .pitch_balance_angle_degrees   = -2.5F,
    .motor_switch_off_angle_degrees = 70.0F,
    .encoder_steps_per_revolution  = 420.0F
};
//constexpr pid_constants_t pitchPID_Default                       { 0.0240F,  0.0F,    0.00020F, 0.0F };
//constexpr pid_constants_t yawRatePID_Default                     { 0.0F,     0.0F,    0.0F,     1.00F };
//constexpr pid_constants_t speedPID_DefaultSerial                 { 0.020F,   0.0F,    0.0F,     0.0F };
//constexpr pid_constants_t speedPID_DefaultParallel               { 0.010F,   0.0F,    0.0F,     0.0F };

constexpr MotorPairController::pid_constants_array_t gDefaultPIDs {{
    { 0.0F,     0.0F,   0.0F,       0.1F, 0.0F },     // ROLL_ANGLE_DEGREES=0,
    { 0.0300F,  0.0F,   0.00020F,   0.1F, 0.0F },     // PITCH_ANGLE_DEGREES
    { 0.0F,     0.0F,   0.0F,       1.0F, 0.0F },     // YAW_RATE_DPS
    { 0.0F,     0.0F,   0.0F,       0.0F, 0.0F },     // SPEED_SERIAL_DPS
    { 0.030F,   0.0F,   0.0F,       0.0F, 0.0F },     // SPEED_PARALLEL_DPS
    { 0.0F,     0.0F,   0.0F,       0.0F, 0.0F }      // POSITION_DEGREES
}};

constexpr MotorPairController::pid_constants_array_t gScaleFactors {{
    { 0.0001F,  0.001F, 0.000002F,  0.01F, 0.01F },    // ROLL_ANGLE_DEGREES=0,
    { 0.0002F,  0.001F, 0.000002F,  0.01F, 0.01F },    // PITCH_ANGLE_DEGREES
    { 0.01F,    0.01F,  0.01F,      0.01F, 0.01F },    // YAW_RATE_DPS
    { 0.01F,    0.01F,  0.00001F,   0.01F, 0.01F },    // SPEED_SERIAL_DPS
    { 0.001F,   0.01F,  0.0001F,    0.01F, 0.01F },    // SPEED_PARALLEL_DPS
    { 0.10F,    0.01F,  0.001F,     0.01F, 0.01F }     // POSITION_DEGREES
}};


MotorPairBase& MotorPairController::allocate_motors()
{
    // Statically allocate the MotorPair object
    static MotorPairTest motor_pair;
    return motor_pair;
}

/*!
Constructor. Sets member data.
*/
MotorPairController::MotorPairController(uint32_t task_interval_microseconds, uint32_t output_to_motors_denominator, MotorPairBase& motor_pair, void* i2c_mutex) :
    VehicleControllerBase(SELF_BALANCING_ROBOT, PID_COUNT, task_interval_microseconds),
    _motor_mixer(motor_pair),
    _output_to_motors_denominator(output_to_motors_denominator),
    _motor_max_speed_dps(gVehicle.max_motor_rpm * 360 / 60),
    _motor_max_speed_dps_reciprocal(1.0F / _motor_max_speed_dps),
    _motor_pair_steps_per_revolution(motor_pair.get_steps_per_revolution()),
    _pitch_balance_angle_degrees(gVehicle.pitch_balance_angle_degrees)
{
    (void)i2c_mutex;

    _motor_mixer.set_motor_switch_off_angle_degrees(gVehicle.motor_switch_off_angle_degrees);

    for (size_t ii = PID_BEGIN; ii < PID_COUNT; ++ii) {
        _PIDS[ii].set_pid(gDefaultPIDs[ii]);
    }

    _PIDS[PITCH_ANGLE_DEGREES].set_integral_max(1.0F);
    _PIDS[PITCH_ANGLE_DEGREES].set_output_saturation_value(1.0F);

    _PIDS[SPEED_SERIAL_DPS].set_integral_max(1.0F);
    _PIDS[SPEED_PARALLEL_DPS].set_integral_max(1.0F);


    // copy of motor_max_speed_dps for telemetry, so telemetry viewer can scale motor speed

    const float yawRateDPS_AtMax_power = _motor_max_speed_dps * gVehicle.wheel_diameter_mm / gVehicle.wheel_track_mm; // =7200 *45/75 = 4320 DPS, this is insanely fast
    static constexpr float maxDesiredYawRateDPS {720.0F};
    _yaw_stick_multiplier = maxDesiredYawRateDPS / yawRateDPS_AtMax_power;
}
// NOLINTEND(cppcoreguidelines-explicit-virtual-functions,hicpp-use-equals-default,hicpp-use-override,modernize-use-equals-default,modernize-use-override,misc-const-correctness)
