#include "buttons_base.h"
#include "dashboard.h"
#include "screen_base.h"


Dashboard::Dashboard(ScreenBase* screen, ButtonsBase* buttons) :
    _screen(screen),
    _buttons(buttons)
{
}

void Dashboard::updateDashboard(dashboard_context_t& ctx)
{
    if (_screen) {
        _screen->update(ctx.ahrs_message_queue, ctx.motor_pair_controller, ctx.receiver);
    }
    if (_buttons) {
        _buttons->update(ctx.motor_pair_controller, ctx.receiver, _screen);
    }
}
