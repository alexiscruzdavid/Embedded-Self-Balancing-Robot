#include "motors_atomic_motion_base.h"
#include <cmath>


// see https://github.com/m5stack/M5Atomic-Motion/blob/master/src/M5AtomicMotion.cpp
// and https://github.com/m5stack/M5AtomS3/blob/main/examples/AtomicBase/AtomicMotion/AtomicMotion.ino
// and https://github.com/m5stack/M5AtomS3/blob/main/src/M5AtomS3.h


MotorsAtomicMotionBase::MotorsAtomicMotionBase(float deadband_power, uint8_t SDA_pin, uint8_t SCL_pin) :
    MotorPairBase(0, CANNOT_REPORT_SPEED, deadband_power),
    _I2C(I2C_ADDRESS, BusI2c::i2c_pins_t{.sda=SDA_pin, .scl=SCL_pin, .irq=BusI2c::IRQ_NOT_SET})
{
}

void MotorsAtomicMotionBase::set_power(float left_power, float right_power)
{
    left_power = scale_power(left_power) * MAX_POWER;
    right_power = scale_power(right_power) * MAX_POWER;
    // set signs so positive power moves motor in a forward direction
    const auto leftOutput =  static_cast<int8_t>(-std::roundf(left_power));
    const auto rightOutput = static_cast<int8_t>( std::roundf(right_power));

    i2c_semaphore_take();

    _I2C.write_register(MOTOR_LEFT, leftOutput);
    _I2C.write_register(MOTOR_RIGHT, rightOutput);

    i2c_semaphore_give();
}
