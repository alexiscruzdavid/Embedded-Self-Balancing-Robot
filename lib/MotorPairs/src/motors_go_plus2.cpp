#include "motors_go_plus2.h"
#include <cmath>


MotorsGoPlus2::MotorsGoPlus2(uint8_t SDA_pin, uint8_t SCL_pin) :
    MotorPairBase(0, CANNOT_REPORT_SPEED),
    _I2C(I2C_ADDRESS, BusI2c::i2c_pins_t{.sda=SDA_pin, .scl=SCL_pin, .irq=BusI2c::IRQ_NOT_SET})
{
}

void MotorsGoPlus2::set_power(float left_power, float right_power)
{
    const float leftClipped = clip(left_power, -1.0F, 1.0F);
    const float rightClipped = clip(right_power, -1.0F, 1.0F);
    // set signs so positive power moves motor in a forward direction
    const auto left = static_cast<int8_t>(-std::roundf(leftClipped * MAX_POWER));
    const auto right = static_cast<int8_t>(-std::roundf(rightClipped * MAX_POWER));

    i2c_semaphore_take();

    _I2C.write_register(MOTOR_LEFT, left);
    _I2C.write_register(MOTOR_RIGHT, right);

    i2c_semaphore_give();
}
