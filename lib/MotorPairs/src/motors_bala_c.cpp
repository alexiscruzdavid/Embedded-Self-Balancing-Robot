#include "motors_bala_c.h"
#if defined(M5_UNIFIED)
#include <M5Unified.h>
#endif
#include <cmath>


MotorsBalaC::MotorsBalaC(float deadband_power) :
    MotorPairBase(0, CANNOT_REPORT_SPEED, deadband_power)
{
    enum { SDA_PIN = 0, SCL_PIN = 26 };
#if defined(M5_UNIFIED)
    Wire.begin(SDA_PIN, SCL_PIN);  // SDA,SCL
#endif
}

void MotorsBalaC::set_power(float left_power, float right_power)
{
    left_power = scale_power(left_power) * MAX_POWER;
    right_power = scale_power(right_power) * MAX_POWER;

    // set signs so positive power moves motor in a forward direction
    const auto leftOutput =  static_cast<int8_t>( std::roundf(left_power));
    const auto rightOutput = static_cast<int8_t>(-std::roundf(right_power));

    i2c_semaphore_take();

#if defined(M5_UNIFIED)
    Wire.beginTransmission(I2C_ADDRESS);
    Wire.write(MOTOR_LEFT);
    Wire.write(leftOutput);
    Wire.endTransmission();

    Wire.beginTransmission(I2C_ADDRESS);
    Wire.write(MOTOR_RIGHT);
    Wire.write(rightOutput);
    Wire.endTransmission();
#else
    (void)leftOutput;
    (void)rightOutput;
#endif

    i2c_semaphore_give();
}
