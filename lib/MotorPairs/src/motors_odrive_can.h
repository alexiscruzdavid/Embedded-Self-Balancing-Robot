#pragma once

#include "motors_odrive.h"

class Motors_ODriveCAN final : public Motors_ODrive {
public:
    explicit Motors_ODriveCAN(float steps_per_revolution) : Motors_ODrive(steps_per_revolution) {}
    bool setup();
    virtual void set_power(float left_power, float right_power) override;
};
