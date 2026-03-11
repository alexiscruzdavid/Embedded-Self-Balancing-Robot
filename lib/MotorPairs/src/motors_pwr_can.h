#pragma once

#include "motor_pair_base.h"

#include <CAN_config.h>
#include <ESP32CAN.h>


class MotorsPwrCAN final : public MotorPairBase {
public:
    MotorsPwrCAN();
public:
    virtual void read_all_encoders() override;
    virtual void set_power(float left_power, float right_power) override;
private:
    enum { ENCODER_STEPS_PER_REVOLUTION = 1024 };
private:
    CAN_frame_t _rxFrame {};
    CAN_frame_t _txFrame {};
};
