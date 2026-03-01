#pragma once

#include <cstdint>

#if defined(FRAMEWORK_USE_FREERTOS)
#if defined(FRAMEWORK_ESPIDF) || defined(FRAMEWORK_ARDUINO_ESP32)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#else
#if defined(FRAMEWORK_ARDUINO_STM32)
#include <STM32FreeRTOS.h>
#endif
#include <FreeRTOS.h>
#include <semphr.h>
#endif
#endif


/*!
Motor pair virtual base class.

Allows the Motor Pair Controller to work with different kinds of motor pairs.
*/
class MotorPairBase {
public:
    enum { I2C_FREQUENCY = 400000 }; // 400 kHz
public:
    enum can_report_speed_e { CANNOT_REPORT_SPEED = 0,  CAN_REPORT_SPEED = 1};
public:
    virtual ~MotorPairBase() = default;
    MotorPairBase(float stepsPerRevolution, can_report_speed_e canReportSpeed, float deadbandPower) :
        _stepsPerRevolution(stepsPerRevolution),
        _canReportSpeed(canReportSpeed),
        _deadbandPower(deadbandPower)
        {}
    MotorPairBase(float stepsPerRevolution, can_report_speed_e canReportSpeed) :
        MotorPairBase(stepsPerRevolution, canReportSpeed, 0.0F)
        {}
public:
#if defined(FRAMEWORK_USE_FREERTOS)
    void setMutex(SemaphoreHandle_t i2cMutex) { _i2cMutex = i2cMutex; }
#endif
    bool canReportPosition() const { return _stepsPerRevolution == 0 ? false : true; }
    int32_t getLeftEncoder() const { return _leftEncoder - _leftEncoderOffset; }
    int32_t getRightEncoder() const { return _rightEncoder - _rightEncoderOffset; }
    float getStepsPerRevolution() const { return _stepsPerRevolution; }
    void resetAllEncoders() { _leftEncoderOffset = _leftEncoder; _rightEncoderOffset = _rightEncoder; }
    bool canReportSpeed() const { return _canReportSpeed; }
    float getLeftSpeed() const { return _leftSpeed; }
    float getRightSpeed() const { return _rightSpeed; }
    float scalePower(float power) const;
    float getDeadbandPower() const { return _deadbandPower; }
    void setDeadbandPower(float deadbandPower) { _deadbandPower = deadbandPower; }
public:
    virtual void readAllEncoders() {};
    virtual void setPower(float leftPower, float rightPower) = 0;
public:
    static float clip(float value, float min, float max) { return value < min ? min : value > max ? max : value; }
protected:
#if defined(FRAMEWORK_USE_FREERTOS)
    inline void i2cSemaphoreTake() const { if (_i2cMutex) { xSemaphoreTake(_i2cMutex, portMAX_DELAY); } }
    inline void i2cSemaphoreGive() const { if (_i2cMutex) { xSemaphoreGive(_i2cMutex); } }
    SemaphoreHandle_t _i2cMutex {nullptr};
#else
    inline void i2cSemaphoreTake() const {}
    inline void i2cSemaphoreGive() const {}
#endif
protected:
    const float _stepsPerRevolution;
    const int _canReportSpeed;
    float _deadbandPower;
    int32_t _leftEncoder {0};
    int32_t _rightEncoder {0};
    int32_t _leftEncoderOffset {0};
    int32_t _rightEncoderOffset {0};
    float _leftSpeed  {0.0F}; // revolutions/second
    float _rightSpeed {0.0F};
};

inline float MotorPairBase::scalePower(float power) const
{
    power = clip(power, -1.0F, 1.0F);
    if (power < 0.0F) {
        power = -_deadbandPower + power * (1.0F - _deadbandPower);
    } else if (power > 0.0F) {
        power = _deadbandPower + power * (1.0F - _deadbandPower);
    }
    return power;
}

