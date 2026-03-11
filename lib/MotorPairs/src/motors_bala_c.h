#pragma once

#include "motor_pair_base.h"
#include <bus_i2c.h>

class MotorsBalaC final : public MotorPairBase {
public:
    explicit MotorsBalaC(float deadband_power);
public:
    static constexpr float MIN_POWER = -127.0F;
    static constexpr float MAX_POWER =  127.0F;
public:
    virtual void set_power(float left_power, float right_power) override;
private:
    enum : uint8_t { I2C_ADDRESS = 0x38 };
    enum : uint8_t { REGISTER_MOTOR_0 = 0x00, REGISTER_MOTOR_1 = 0x01 };

    // map left and right motors to MOTOR_1 and MOTOR_0
    enum : uint8_t { MOTOR_LEFT = REGISTER_MOTOR_1, MOTOR_RIGHT = REGISTER_MOTOR_0 };
};

