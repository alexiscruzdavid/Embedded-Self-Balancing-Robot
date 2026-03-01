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
MotorPairBase& MotorPairController::allocateMotors()
{
    // Statically allocate the MotorPair object as defined by the build flags.
#if defined(MOTORS_BALA_2)
    static MotorsBala2 motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_BALA_C)
    //static MotorsBalaC motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
    static MotorsBalaC motors(MOTOR_DEADBAND_POWER);// NOLINT(misc-const-correctness) false positive
    //motors.setDeadbandPower(MOTOR_DEADBAND_POWER);
#elif defined(MOTORS_4_ENCODER_MOTOR)
    static Motors4EncoderMotor motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN, gVehicle.encoderStepsPerRevolution);// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_GO_PLUS_2)
    static MotorsGoPlus2 motors(MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_ATOMIC_MOTION_BASE)
    static MotorsAtomicMotionBase motors(MOTOR_DEADBAND_POWER, MOTOR_SDA_PIN, MOTOR_SCL_PIN);// NOLINT(misc-const-correctness) false positive
    //motors.setDeadbandPower(MOTOR_DEADBAND_POWER);
#elif defined(MOTORS_PWR_CAN)
    static MotorsPwrCAN motors;// NOLINT(misc-const-correctness) false positive
#elif defined(MOTORS_O_DRIVE_CAN)
    static Motors_ODriveCAN motors(gVehicle.encoderStepsPerRevolution);
    motors.setup();
#elif defined(MOTORS_O_DRIVE_TWAI)
    static Motors_ODriveTWAI motors(gVehicle.encoderStepsPerRevolution);
    motors.setup();
#elif defined(MOTORS_ROLLER_CAN)
#elif defined(MOTORS_GPIO)
    const MotorsGPIO::pins_t pins = MOTOR_GPIO_PINS;
    static MotorsGPIO motors(pins);// NOLINT(misc-const-correctness) false positive
#endif

    return motors;
}

MotorPairController::MotorPairController(uint32_t taskIntervalMicroseconds, uint32_t outputToMotorsDenominator, MotorPairBase& motorPair, void* i2cMutex) :
    MotorPairController(taskIntervalMicroseconds, outputToMotorsDenominator, motorPair, i2cMutex, gVehicle)
{
}


/*!
Constructor. Sets member data.
*/
MotorPairController::MotorPairController(uint32_t taskIntervalMicroseconds, uint32_t outputToMotorsDenominator, MotorPairBase& motorPair, void* i2cMutex, const vehicle_t& vehicle) :
    VehicleControllerBase(SELF_BALANCING_ROBOT, PID_COUNT, taskIntervalMicroseconds),
    _motorMixer(motorPair),
    _outputToMotorsDenominator(outputToMotorsDenominator),
    _motor_max_speed_dps(vehicle.maxMotorRPM * 360 / 60),
    _motor_max_speed_dps_reciprocal(1.0F / _motor_max_speed_dps),
    _motorPairStepsPerRevolution(motorPair.getStepsPerRevolution()),
    _pitchBalanceAngleDegrees(vehicle.pitchBalanceAngleDegrees)
{

#if defined(I2C_MUTEX_REQUIRED)
    motorPair.setMutex(static_cast<SemaphoreHandle_t>(i2cMutex));
#else
    (void)i2cMutex;
#endif

    _motorMixer.setMotorSwitchOffAngleDegrees(vehicle.motorSwitchOffAngleDegrees);

    const float deltaT = static_cast<float>(taskIntervalMicroseconds) / 1000000.0F;
    _pitchAngleDTermFilter.set_cutoff_frequency(50.0F, deltaT);
/*
gain20=0.493995
gain40=0.661307
gain60=0.745469
gain70=0.796129
gain100=0.829970
*/
    _PIDS[PITCH_ANGLE_DEGREES].set_integral_max(1.0F);
    _PIDS[PITCH_ANGLE_DEGREES].set_output_saturation_value(1.0F);

    _speedFilter.init(0.8F);
    //_PIDS[SPEED_DPS].set_integral_max(1.0F);

    const float yawRateDPS_AtMaxPower = _motor_max_speed_dps * vehicle.wheelDiameterMM / vehicle.wheelTrackMM; // =7200 *45/75 = 4320 DPS, this is insanely fast
    static constexpr float maxDesiredYawRateDPS {720.0F};
    _yawStickMultiplier = maxDesiredYawRateDPS / yawRateDPS_AtMaxPower;
}
