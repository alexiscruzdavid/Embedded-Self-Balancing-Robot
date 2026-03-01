#include "ButtonsM5.h"

#if defined(M5_STACK)
#include <M5Stack.h>
#elif defined(M5_UNIFIED)
#include <M5Unified.h>
#endif
#include <MotorPairController.h>
#include <receiver_base.h>
#include <ScreenBase.h>


ButtonsM5::ButtonsM5(MotorPairController& motorPairController, const ReceiverBase& receiver, ScreenBase* screen) :
    ButtonsBase(motorPairController, receiver, screen)
{
    const int screen_size_x = _screen->get_screen_size_x();
    _drawPosX = (screen_size_x == 128) ? 115 : screen_size_x - 20;
    const int screen_size_y = _screen->get_screen_size_y();
    _drawPosY = (screen_size_y == 128) ? 115 : screen_size_y - 20;
}

/*!
Handle any button presses.

1. BtnA turns the motors on or off.
2. BtnB initiates binding (pairing).
3. BtcC cycles through the different screen modes.
*/
void ButtonsM5::update()
{
    M5.update();
    if (M5.BtnA.wasPressed()) {
        // BtnA turns the motors on or off
        if (_motorPairController.motorsIsOn()) {
            _motorPairController.motorsSwitchOff();
        } else {
            _motorPairController.motorsSwitchOn();
        }
        M5.Lcd.setCursor(_drawPosX, _drawPosY);
        M5.Lcd.print('A');
    } else if (M5.BtnA.wasReleased()) {
        M5.Lcd.setCursor(_drawPosX, _drawPosY);
        M5.Lcd.printf("  ");
    }

#if defined(M5_ATOM) // M5 Atom has only BtnA
    if (M5.BtnA.wasDoubleClicked()) {
        // M5 Atom has only one button
        // Use double click of BtnA for cycling through screen modes
        _screen->next_screen_mode();
    }
#else
    if (M5.BtnB.wasPressed()) {
        // BtnB initiates binding
        _receiver.broadcast_my_eui();
        M5.Lcd.setCursor(_drawPosX, _drawPosY);
        M5.Lcd.print('B');
    } else if (M5.BtnB.wasReleased()) {
        M5.Lcd.setCursor(_drawPosX, _drawPosY);
        M5.Lcd.printf("  ");
    }
#if defined(M5_STACK)
    if (M5.BtnC.wasPressed()) {
        // BtnC cycles through the different screen modes
        _screen->next_screen_mode();
    }
#else
    if (M5.BtnC.wasPressed() || M5.BtnB.wasDoubleClicked()) {
        // BtnC cycles through the different screen modes
        _screen->next_screen_mode();
    }
    if (M5.BtnPWR.wasDoubleClicked()) {
        M5.Power.powerOff();
        /*switch (M5.getBoard()) {
        case m5::board_t::board_M5StickC:
        case m5::board_t::board_M5StickCPlus:
        case m5::board_t::board_M5StickCPlus2:
            // double click of BtnB switches off
            M5.Power.powerOff();
            break;
        default:
            // do nothing
            break;
        }*/
    }
#endif // defined(M5_STACK)
#endif //defined(M5_ATOM)
}
