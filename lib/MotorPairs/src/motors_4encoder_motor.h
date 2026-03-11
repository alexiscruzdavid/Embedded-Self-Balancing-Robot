#pragma once

#include "motor_pair_base.h"
#include <bus_i2c.h>


class Motors4EncoderMotor final : public MotorPairBase {
public:
    Motors4EncoderMotor(uint8_t SDA_pin, uint8_t SCL_pin, float encoder_steps_per_revolution);
public:
    virtual void read_all_encoders() override;
    virtual void set_power(float left_power, float right_power) override;
    float get_current() const;
    float get_voltage() const;
private:
    static constexpr float MIN_POWER = -127.0F;
    static constexpr float MAX_POWER =  127.0F;

    static constexpr uint8_t I2C_ADDRESS = 0x24;

    enum : uint8_t { MOTOR_0 = 0, MOTOR_1 = 1, MOTOR_2 = 2, MOTOR_3 = 3 };

    enum : uint8_t { REGISTER_PWM_DUTY   = 0x20 };
    enum : uint8_t { REGISTER_ENCODER    = 0x30 };
    enum : uint8_t { REGISTER_SPEED      = 0x40 };
    enum : uint8_t { REGISTER_CONFIGURE  = 0x50 };
    enum : uint8_t { REGISTER_CURRENT    = 0x90 };
    enum : uint8_t { REGISTER_ADC_8_BIT  = 0xA0 };
    enum : uint8_t { REGISTER_ADC_12_BIT = 0xB0 };

    enum : uint8_t { NORMAL_MODE = 0x00, POSITION_MODE = 0x01, SPEED_MODE = 0x02 };

    // map left and right motors to MOTOR_0 and MOTOR_1
    static constexpr uint8_t MOTOR_LEFT = MOTOR_0;
    static constexpr uint8_t MOTOR_RIGHT = MOTOR_1;
private:
    BusI2c _I2C;
};
