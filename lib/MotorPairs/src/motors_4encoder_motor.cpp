#include "motors_4encoder_motor.h"
#include <array>
#include <cmath>
#include <cstring>


// see https://github.com/m5stack/M5Module-4_encoderMotor/blob/main/src/M5Module4_encoderMotor.cpp
// and https://github.com/m5stack/M5Core2/blob/ede1d33798e6bfa1117a7a346176ed9d24e54178/examples/Module/4_encoderMotor/4_encoderMotor.ino


Motors4EncoderMotor::Motors4EncoderMotor(uint8_t SDA_pin, uint8_t SCL_pin, float encoder_steps_per_revolution) :
    MotorPairBase(encoder_steps_per_revolution, CANNOT_REPORT_SPEED),
    _I2C(I2C_ADDRESS, BusI2c::i2c_pins_t{.sda=SDA_pin, .scl=SCL_pin, .irq=BusI2c::IRQ_NOT_SET})
{
    // cppcheck-suppress badBitmaskCheck
    _I2C.write_register(REGISTER_CONFIGURE | (MOTOR_LEFT << 4), NORMAL_MODE);

    _I2C.write_register(REGISTER_CONFIGURE | (MOTOR_RIGHT << 4), NORMAL_MODE);
}

void Motors4EncoderMotor::read_all_encoders()
{
    std::array<uint8_t, 4> data;

    i2c_semaphore_take();

    // cppcheck-suppress badBitmaskCheck
    _I2C.read_register(REGISTER_ENCODER | (MOTOR_LEFT << 2), &data[0], 4);
    _left_encoder =   ((data[0] << 24) | (data[1] << 16) | (data[2] << 8) | data[3]);
    _I2C.read_register(REGISTER_ENCODER | (MOTOR_RIGHT << 2), &data[0], 4);
    _right_encoder = -((data[0] << 24) | (data[1] << 16) | (data[2] << 8) | data[3]);

    // this speed value is very coarse and not useful for PID control
    // cppcheck-suppress badBitmaskCheck
    _left_speed = _I2C.read_register(REGISTER_SPEED | MOTOR_LEFT);
    _right_speed = _I2C.read_register(REGISTER_SPEED | MOTOR_RIGHT);

    i2c_semaphore_give();
}

void Motors4EncoderMotor::set_power(float left_power, float right_power)
{
    const float leftClipped = clip(left_power, -1.0F, 1.0F);
    const float rightClipped = clip(right_power, -1.0F, 1.0F);
    // set signs so positive power moves motor in a forward direction
    const auto leftOutput =  static_cast<int8_t>( std::roundf(leftClipped * MAX_POWER)); // NOLINT(hicpp-use-auto,modernize-use-auto)
    const auto rightOutput = static_cast<int8_t>(-std::roundf(rightClipped * MAX_POWER));

    i2c_semaphore_take();
    // cppcheck-suppress badBitmaskCheck
    _I2C.write_register(REGISTER_PWM_DUTY | MOTOR_LEFT, leftOutput);
    _I2C.write_register(REGISTER_PWM_DUTY | MOTOR_RIGHT, rightOutput);
    i2c_semaphore_give();
}

float Motors4EncoderMotor::get_current() const
{
    std::array<uint8_t, 4> data;

    i2c_semaphore_take();
    _I2C.read_register(REGISTER_CURRENT, &data[0], sizeof(data));
    i2c_semaphore_give();

    float current;
    memcpy(&current, &data[0], sizeof(data));

    return current;
}

float Motors4EncoderMotor::get_voltage() const
{
    i2c_semaphore_take();
    const uint8_t v = _I2C.read_register(REGISTER_ADC_8_BIT);
    i2c_semaphore_give();

    const float voltage = static_cast<float>(v) / 255.0F * 3.3F / 0.16F;

    return voltage;
}
