#include "motors_atomic_motion_base.h"
#include <cmath>


// see https://github.com/m5stack/M5Atomic-Motion/blob/master/src/M5AtomicMotion.cpp
// and https://github.com/m5stack/M5AtomS3/blob/main/examples/AtomicBase/AtomicMotion/AtomicMotion.ino
// and https://github.com/m5stack/M5AtomS3/blob/main/src/M5AtomS3.h


MotorsAtomicMotionBase::MotorsAtomicMotionBase(float deadbandPower, uint8_t SDA_pin, uint8_t SCL_pin) :
    MotorPairBase(0, CANNOT_REPORT_SPEED, deadbandPower),
    _I2C(I2C_ADDRESS, BusI2c::i2c_pins_t{.sda=SDA_pin, .scl=SCL_pin, .irq=BusI2c::IRQ_NOT_SET})
{
}

void MotorsAtomicMotionBase::setPower(float leftPower, float rightPower)
{
    leftPower = scalePower(leftPower) * MAX_POWER;
    rightPower = scalePower(rightPower) * MAX_POWER;
    // set signs so positive power moves motor in a forward direction
    const auto leftOutput =  static_cast<int8_t>(-std::roundf(leftPower));
    const auto rightOutput = static_cast<int8_t>( std::roundf(rightPower));

    i2cSemaphoreTake();

    _I2C.write_register(MOTOR_LEFT, leftOutput);
    _I2C.write_register(MOTOR_RIGHT, rightOutput);

    i2cSemaphoreGive();
}
