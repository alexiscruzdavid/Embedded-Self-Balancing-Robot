#include "motors_gpio.h"
#include <cmath>

#if defined(FRAMEWORK_RPI_PICO)
#include <hardware/gpio.h>
#include <hardware/pwm.h>
#elif defined(FRAMEWORK_ESPIDF)
#include <driver/ledc.h>
#elif defined(FRAMEWORK_STM32_CUBE)
#elif defined(FRAMEWORK_TEST)
#else // defaults to FRAMEWORK_ARDUINO

#if defined(FRAMEWORK_ARDUINO_ESP32)
#if !defined(TARGET_M5STACK_STICKC_BALAC)
#include <esp32-hal-ledc.h>
#else
#include <Arduino.h>
#endif

#endif
#endif // FRAMEWORK

namespace {
// Motor channels
constexpr int motorLeft  = 0;
constexpr int motorRight = 1;
constexpr int servoLeft  = 2;
constexpr int servoRight = 3;
}; // end namespace


MotorsGPIO::MotorsGPIO(const pins_t& pins) :
    MotorPairBase(0, CANNOT_REPORT_SPEED),
    _pins(pins)
{
#if defined(FRAMEWORK_ARDUINO_ESP32)
    // Motor PWM frequencyHz
    constexpr int frequencyHz = 150000;

    // PWM resolutionBits
    constexpr int resolutionBits = 8;

#if defined(FRAMEWORK_ARDUINO_ESP32_V2)
    ledcSetup(0, frequencyHz, resolutionBits);
    ledcSetup(1, frequencyHz, resolutionBits);
    ledcSetup(2, frequencyHz, resolutionBits);
    ledcSetup(3, frequencyHz, resolutionBits);

    ledcAttachPin(pins.motorLeft, motorLeft);
    ledcAttachPin(pins.motorRight, motorRight);
    ledcAttachPin(pins.servoLeft, servoLeft);
    ledcAttachPin(pins.servoRight, servoRight);
#else
    ledcAttach(pins.motorLeft, frequencyHz, resolutionBits);
    ledcAttach(pins.motorRight, frequencyHz, resolutionBits);
#endif

#endif
}

void MotorsGPIO::set_power(float left_power, float right_power)
{
#if defined(FRAMEWORK_ARDUINO_ESP32)
    left_power = scale_power(left_power) * MAX_POWER;
    right_power = scale_power(right_power) * MAX_POWER;

    // set signs so positive power moves motor in a forward direction
    const auto leftOutput =  static_cast<int8_t>( roundf(left_power)); // NOLINT(hicpp-use-auto,modernize-use-auto)
    const auto rightOutput = static_cast<int8_t>(-roundf(right_power));
#if defined(FRAMEWORK_ARDUINO_ESP32_V2)
    ledcWrite(0,  leftOutput);
    ledcWrite(1, rightOutput);
#else
    ledcWrite(_pins.motorLeft,  leftOutput);
    ledcWrite(_pins.motorRight, rightOutput);
#endif
#else
    (void)left_power;
    (void)right_power;
#endif
}
