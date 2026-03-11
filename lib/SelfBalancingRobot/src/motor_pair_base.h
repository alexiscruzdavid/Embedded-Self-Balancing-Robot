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
    MotorPairBase(float steps_per_revolution, can_report_speed_e can_report_speed, float deadband_power) :
        _steps_per_revolution(steps_per_revolution),
        _can_report_speed(can_report_speed),
        _deadband_power(deadband_power)
        {}
    MotorPairBase(float steps_per_revolution, can_report_speed_e can_report_speed) :
        MotorPairBase(steps_per_revolution, can_report_speed, 0.0F)
        {}
public:
#if defined(FRAMEWORK_USE_FREERTOS)
    void set_mutex(SemaphoreHandle_t i2c_mutex) { _i2c_mutex = i2c_mutex; }
#endif
    bool can_report_position() const { return _steps_per_revolution == 0 ? false : true; }
    int32_t get_left_encoder() const { return _left_encoder - _left_encoder_offset; }
    int32_t get_right_encoder() const { return _right_encoder - _right_encoder_offset; }
    float get_steps_per_revolution() const { return _steps_per_revolution; }
    void reset_all_encoders() { _left_encoder_offset = _left_encoder; _right_encoder_offset = _right_encoder; }
    bool can_report_speed() const { return _can_report_speed; }
    float get_Left_speed() const { return _left_speed; }
    float get_right_speed() const { return _right_speed; }
    float scale_power(float power) const;
    float get_deadband_power() const { return _deadband_power; }
    void set_deadband_power(float deadband_power) { _deadband_power = deadband_power; }
public:
    virtual void read_all_encoders() {};
    virtual void set_power(float left_power, float right_power) = 0;
public:
    static float clip(float value, float min, float max) { return value < min ? min : value > max ? max : value; }
protected:
#if defined(FRAMEWORK_USE_FREERTOS)
    inline void i2c_semaphore_take() const { if (_i2c_mutex) { xSemaphoreTake(_i2c_mutex, portMAX_DELAY); } }
    inline void i2c_semaphore_give() const { if (_i2c_mutex) { xSemaphoreGive(_i2c_mutex); } }
    SemaphoreHandle_t _i2c_mutex {nullptr};
#else
    inline void i2c_semaphore_take() const {}
    inline void i2c_semaphore_give() const {}
#endif
protected:
    const float _steps_per_revolution;
    const int _can_report_speed;
    float _deadband_power;
    int32_t _left_encoder {0};
    int32_t _right_encoder {0};
    int32_t _left_encoder_offset {0};
    int32_t _right_encoder_offset {0};
    float _left_speed  {0.0F}; // revolutions/second
    float _right_speed {0.0F};
};

inline float MotorPairBase::scale_power(float power) const
{
    power = clip(power, -1.0F, 1.0F);
    if (power < 0.0F) {
        power = -_deadband_power + power * (1.0F - _deadband_power);
    } else if (power > 0.0F) {
        power = _deadband_power + power * (1.0F - _deadband_power);
    }
    return power;
}

