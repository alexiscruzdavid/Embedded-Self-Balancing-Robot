#pragma once

#include <cstdint>

class AhrsMessageQueue;
class ButtonsBase;
class MotorPairController;
class Motor_mixerBase;
class ReceiverBase;
class ScreenBase;

struct dashboard_context_t {
    const AhrsMessageQueue& ahrs_message_queue;
    MotorPairController& motor_pair_controller;
    const ReceiverBase& receiver;
};


class Dashboard {
public:
    Dashboard(ScreenBase* screen, ButtonsBase* buttons);
private:
    // Dashboard is not copyable or moveable
    Dashboard(const Dashboard&) = delete;
    Dashboard& operator=(const Dashboard&) = delete;
    Dashboard(Dashboard&&) = delete;
    Dashboard& operator=(Dashboard&&) = delete;
public:
    void update_dashboard(uint32_t tick_count, dashboard_context_t& ctx); //!< Dashboard _task function, called by _task
private:
    ScreenBase* _screen {nullptr};
    ButtonsBase* _buttons {nullptr};
    uint32_t _screen_tick_count {0};
    uint32_t _buttons_tick_count {0};
};
