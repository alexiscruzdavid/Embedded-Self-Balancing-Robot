#include "buttons_base.h"
#include "dashboard.h"
#include "screen_base.h"


Dashboard::Dashboard(ScreenBase* screen, ButtonsBase* buttons) :
    _screen(screen),
    _buttons(buttons)
{
}

void Dashboard::update_dashboard(uint32_t tick_count, dashboard_context_t& ctx)
{
    // screen and button update tick counts are co-prime, so screen and buttons are not normally updated in same loop
    // update the screen every 101 ticks (0.1 seconds)
    if (tick_count - _screen_tick_count > 101) {
        _screen_tick_count = tick_count;
        if (_screen) {
            _screen->update(ctx.ahrs_message_queue, ctx.motor_pair_controller, ctx.receiver);
        }
    }
    // update the buttons every 149 ticks (0.15 seconds)
    if (tick_count - _buttons_tick_count > 149) {
        _buttons_tick_count = tick_count;
        if (_buttons) {
            _buttons->update(ctx.motor_pair_controller, ctx.receiver, _screen);
        }
    }
}
