#include "motor_pair_controller_defaults.h"

#include "motor_pair_base.h"

#include <ahrs.h>

#if defined(MOTORS_4_ENCODER_MOTOR)
#include "motors_4encoder_motor.h"
#elif defined(MOTORS_ATOMIC_MOTION_BASE)
#include "motors_atomic_motion_base.h"
#elif defined(MOTORS_BALA_2)
#include "motors_bala2.h"
#elif defined(MOTORS_BALA_C)
#include "motors_bala_c.h"
#elif defined(MOTORS_GO_PLUS_2)
#include "motors_go_plus2.h"
#elif defined(MOTORS_PWR_CAN)
#include "motors_pwr_can.h"
#elif defined(MOTORS_O_DRIVE_CAN)
#include "motors_odrive_can.h"
#elif defined(MOTORS_O_DRIVE_TWAI)
#include "motors_odrive_twai.h"
#elif defined(MOTORS_GPIO)
#include "motors_gpio.h"
#else
#error "No MOTORS defined"
#endif

/*!
Statically allocate the motors according to the build flags.
*/
MotorPairBase& MotorPairController::allocate_motors()
{
    // Statically allocate the MotorPair object as defined by the build flags.
#if defined(MOTORS_BALA_2)
    static MotorsBala2 motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_BALA_C)
    //static MotorsBalaC motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
    static MotorsBalaC motors(MOTOR_DEADBAND_POWER);// NOLINT(misc-const-correctness) false positive
    //motors.set_deadband_power(MOTOR_DEADBAND_POWER);
#elif defined(MOTORS_4_ENCODER_MOTOR)
    static Motors4EncoderMotor motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN, gVehicle.encoder_steps_per_revolution);// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_GO_PLUS_2)
    static MotorsGoPlus2 motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_ATOMIC_MOTION_BASE)
    static MotorsAtomicMotionBase motors(MOTOR_DEADBAND_POWER, MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
    //motors.set_deadband_power(MOTOR_DEADBAND_POWER);
#elif defined(MOTORS_PWR_CAN)
    static MotorsPwrCAN motors;// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_O_DRIVE_CAN)
    static Motors_ODriveCAN motors(gVehicle.encoder_steps_per_revolution);
    motors.setup();
#elif defined(MOTORS_O_DRIVE_TWAI)
    static Motors_ODriveTWAI motors(gVehicle.encoder_steps_per_revolution);
    motors.setup();
#elif defined(MOTORS_ROLLER_CAN)
#elif defined(MOTORS_GPIO)
    const MotorsGPIO::pins_t pins = MOTOR_GPIO_PINS;
    static MotorsGPIO motors(pins);// NOLINT(misc-const-correctness) false positive
#endif

    return motors;
}

MotorPairController::MotorPairController(uint32_t task_interval_microseconds, uint32_t output_to_motors_denominator, MotorPairBase& motor_pair, void* i2c_mutex) :
    MotorPairController(task_interval_microseconds, output_to_motors_denominator, motor_pair, i2c_mutex, gVehicle)
{
}


/*!
Constructor. Sets member data.
*/
MotorPairController::MotorPairController(uint32_t task_interval_microseconds, uint32_t output_to_motors_denominator, MotorPairBase& motor_pair, void* i2c_mutex, const vehicle_t& vehicle) :
    VehicleControllerBase(SELF_BALANCING_ROBOT, PID_COUNT, task_interval_microseconds),
    _motor_mixer(motor_pair),
    _output_to_motors_denominator(output_to_motors_denominator),
    _motor_max_speed_dps(vehicle.max_motor_rpm * 360 / 60),
    _motor_max_speed_dps_reciprocal(1.0F / _motor_max_speed_dps),
    _motor_pair_steps_per_revolution(motor_pair.get_steps_per_revolution()),
    _pitch_balance_angle_degrees(vehicle.pitch_balance_angle_degrees)
{

#if defined(I2C_MUTEX_REQUIRED)
    motor_pair.set_mutex(static_cast<SemaphoreHandle_t>(i2c_mutex));
#else
    (void)i2c_mutex;
#endif

    _motor_mixer.set_motor_switch_off_angle_degrees(vehicle.motor_switch_off_angle_degrees);

    const float delta_t = static_cast<float>(task_interval_microseconds) / 1000000.0F;
    _pitch_angle_dterm_filter.set_cutoff_frequency(50.0F, delta_t);
/*
gain20=0.493995
gain40=0.661307
gain60=0.745469
gain70=0.796129
gain100=0.829970
*/
    _PIDS[PITCH_ANGLE_DEGREES].set_integral_max(1.0F);
    _PIDS[PITCH_ANGLE_DEGREES].set_output_saturation_value(1.0F);

    _speed_filter.init(0.8F);
    //_PIDS[SPEED_DPS].set_integral_max(1.0F);

    const float yawRateDPS_AtMax_power = _motor_max_speed_dps * vehicle.wheel_diameter_mm / vehicle.wheel_track_mm; // =7200 *45/75 = 4320 DPS, this is insanely fast
    static constexpr float maxDesiredYawRateDPS {720.0F};
    _yaw_stick_multiplier = maxDesiredYawRateDPS / yawRateDPS_AtMax_power;
}
