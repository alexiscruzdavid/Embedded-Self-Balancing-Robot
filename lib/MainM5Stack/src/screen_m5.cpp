#include "motor_pair_controller.h"
#include "screen_m5.h"

#include <ahrs.h>
#include <ahrs_message_queue.h>
#if defined(M5_STACK)
#include <M5Stack.h>
#elif defined(M5_UNIFIED)
#include <M5Unified.h>
#endif
#include <receiver_atom_joystick.h>
#include <sv_telemetry_data.h>


enum {
    SCREEN_WIDTH_M5_ATOM_S3 = 128,
    SCREEN_WIDTH_M5_STICK_C = 80,
    SCREEN_WIDTH_M5_STICK_C_PLUS = 135,
    SCREEN_WIDTH_M5_CORE = 320,
    SCREEN_WIDTH_M5_CORE_INK = 200,
    SCREEN_WIDTH_M5_PAPER=540
};

enum {
    SCREEN_HEIGHT_M5_ATOM_S3 = 128,
    SCREEN_HEIGHT_M5_STICK_C = 80,
    SCREEN_HEIGHT_M5_STICK_C_PLUS = 135,
    SCREEN_HEIGHT_M5_CORE = 240,
    SCREEN_HEIGHT_M5_CORE_INK = 200,
    SCREEN_HEIGHT_M5_PAPER=960
};

static constexpr float RADIANS_TO_DEGREES {180.0 / M_PI};

ScreenM5::ScreenM5() :
    _screenSize(screenSize()),
    _screenRotation_offset(
        (_screenSize == SIZE_80x160 || _screenSize == SIZE_135x240) ? 1 :
        _screenSize == SIZE_128x128 ? -1 :
         0)
{
    M5.Lcd.setRotation(_screen_mode + _screenRotation_offset);
    M5.Lcd.setTextSize(_screenSize == ScreenM5::SIZE_128x128 || _screenSize == ScreenM5::SIZE_80x160 || _screenSize == ScreenM5::SIZE_135x240 ? 1 : 2);
    M5.Lcd.fillScreen(TFT_BLACK);
}

ScreenM5::screen_size_e ScreenM5::screenSize()
{
    M5.Lcd.setRotation(1); // set to default, to find screen size

    screen_size_e screenSize;
    switch (M5.Lcd.height()) {
    case SCREEN_HEIGHT_M5_ATOM_S3:
        screenSize = SIZE_128x128;
        _screen_size_x = 128;
        _screen_size_y = 128;
        break;
    case SCREEN_WIDTH_M5_STICK_C: // M5_STICK_C rotated by default
        screenSize = SIZE_80x160;
        _screen_size_x = 80;
        _screen_size_y = 160;
        break;
    case SCREEN_WIDTH_M5_STICK_C_PLUS: // M5_STICK_C_PLUS rotated by default
        screenSize = SIZE_135x240;
        _screen_size_x = 135;
        _screen_size_y = 240;
        break;
    case SCREEN_HEIGHT_M5_CORE:
        screenSize = SIZE_320x240;
        _screen_size_x = 320;
        _screen_size_y = 240;
        break;
    case SCREEN_HEIGHT_M5_CORE_INK:
        screenSize = SIZE_200x200;
        _screen_size_x = 200;
        _screen_size_y = 200;
        break;
    case SCREEN_HEIGHT_M5_PAPER:
        screenSize = SIZE_540x960;
        _screen_size_x = 5400;
        _screen_size_y = 9600;
        break;
    default:
        screenSize = SIZE_320x240;
        _screen_size_x = 320;
        _screen_size_y = 240;
        break;
    }
    return screenSize;
}

void ScreenM5::set_screen_mode(ScreenM5::mode_e screen_mode)
{
    _screen_mode = screen_mode;

    if (_screen_mode == MODE_QRCODE) {
        M5.Lcd.setRotation(MODE_NORMAL + _screenRotation_offset);
        M5.Lcd.fillScreen(TFT_BLACK);
        if (M5.Lcd.width() > M5.Lcd.height()) {
            M5.Lcd.qrcode("https://github.com/martinbudden/SelfBalancingRobot", (M5.Lcd.width() - M5.Lcd.height())/2, 0, M5.Lcd.height(), 6);
        } else {
            M5.Lcd.qrcode("https://github.com/martinbudden/SelfBalancingRobot", 0, (M5.Lcd.height() - M5.Lcd.width())/2, M5.Lcd.width(), 6);
        }
    } else {
        M5.Lcd.setRotation(_screen_mode + _screenRotation_offset);
        update_screen_and_template();
    }
}

/*!
Cycles through the different screen modes.
*/
void ScreenM5::next_screen_mode()
{
    const mode_e screen_mode =
        _screen_mode == ScreenM5::MODE_NORMAL ? ScreenM5::MODE_INVERTED :
        _screen_mode == ScreenM5::MODE_INVERTED ? ScreenM5::MODE_QRCODE :
        ScreenM5::MODE_NORMAL;
    set_screen_mode(screen_mode);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdouble-promotion"
/*!
Utility function to display a MAC address.
*/
void ScreenM5::display_eui(const char* prompt, const ReceiverBase::EUI_48_t& eui)
{
    M5.Lcd.printf("%s%02X:%02X:%02X:%02X:%02X:%02X", prompt, eui.octets[0], eui.octets[1], eui.octets[2], eui.octets[3], eui.octets[4], eui.octets[5]); // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
}

/*!
Utility function to display a MAC address in a compact format, for devices with small screens.
*/
void ScreenM5::display_eui_compact(const char* prompt, const ReceiverBase::EUI_48_t& eui)
{
    M5.Lcd.printf("%s%02x%02x%02x:%02x%02x%02x", prompt, eui.octets[0], eui.octets[1], eui.octets[2], eui.octets[3], eui.octets[4], eui.octets[5]); // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
}

void ScreenM5::update_template_128x128(const ReceiverBase& receiver) const
{
    M5.Lcd.setCursor(0, 10);
    display_eui("M:", receiver.get_my_eui());

    int32_t yPos = 50;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("Gyro");

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("Acc");

    yPos = 95;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("T:");
    M5.Lcd.setCursor(60, yPos);
    M5.Lcd.printf("R:");

    yPos += 10;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("Y:");
    M5.Lcd.setCursor(60, yPos);
    M5.Lcd.printf("P:");

    M5.Lcd.setCursor(0, 118);
    M5.Lcd.printf("M:");

    M5.Lcd.setCursor(60, 118);
    M5.Lcd.printf("I:");
}

void ScreenM5::update_received_data_128x128(const ReceiverBase& receiver) const
{
    if (!_remote_eui_updated) {
        M5.Lcd.setCursor(0, 20);
        display_eui("J:", receiver.get_primary_peer_eui());
    }

    // M5StickC
    int32_t yPos = 95;
    const receiver_controls_t controls = receiver.get_controls();

    M5.Lcd.setCursor(12, yPos);
    M5.Lcd.printf("%7.3f", controls.throttle);
    M5.Lcd.setCursor(72, yPos);
    M5.Lcd.printf("%7.3f", controls.roll);

    yPos += 10;
    M5.Lcd.setCursor(12, yPos);
    M5.Lcd.printf("%7.3f", controls.yaw);
    M5.Lcd.setCursor(72, yPos);
    M5.Lcd.printf("%7.3f", controls.pitch);
}

void ScreenM5::update_128x128(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const
{
    int32_t yPos = 35;

    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("pi:%5.0f", ahrsData.pitch);

    M5.Lcd.setCursor(60, yPos);
    M5.Lcd.printf("ro:%5.0f", ahrsData.roll);

    yPos += 25;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("x:%4.0f y:%4.0f z:%4.0f", ahrsData.gyro_rps.x*RADIANS_TO_DEGREES, ahrsData.gyro_rps.y*RADIANS_TO_DEGREES, ahrsData.gyro_rps.z*RADIANS_TO_DEGREES);

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("x:%4.1f y:%4.1f z:%4.1f", ahrsData.acc.x, ahrsData.acc.y, ahrsData.acc.z);

    M5.Lcd.setCursor(12, 118);
    const bool motors_is_on = motor_pair_controller.get_motor_mixer().motors_is_on();
    M5.Lcd.print(motors_is_on ? "ON " : "OFF");

    M5.Lcd.setCursor(72, 118);
    //!!M5.Lcd.printf("%2d  ", static_cast<int>(receiver.get_tick_count_delta()));
}

void ScreenM5::update_template_80x160(const ReceiverBase& receiver) const
{
    M5.Lcd.setCursor(0, 10);
    display_eui_compact("", receiver.get_my_eui());

    int32_t yPos = 90;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("T:");

    yPos += 10;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("R:");

    yPos += 10;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("P:");

    yPos += 10;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("Y:");

    M5.Lcd.setCursor(0, 150);
    M5.Lcd.printf("M:");

    M5.Lcd.setCursor(40, 150);
    M5.Lcd.printf("I:");
}

void ScreenM5::update_received_data_80x160(const ReceiverBase& receiver) const
{
    if (!_remote_eui_updated) {
        M5.Lcd.setCursor(0, 20);
        display_eui_compact("", receiver.get_primary_peer_eui());
    }
    // M5StickC
    int32_t yPos = 90;
    M5.Lcd.setCursor(12, yPos);
    const receiver_controls_t controls = receiver.get_controls();
    M5.Lcd.printf("%7.3f", controls.throttle);

    yPos += 10;
    M5.Lcd.setCursor(12, yPos);
    M5.Lcd.printf("%7.3f", controls.roll);

    yPos += 10;
    M5.Lcd.setCursor(12, yPos);
    M5.Lcd.printf("%7.3f", controls.pitch);

    yPos += 10;
    M5.Lcd.setCursor(12, yPos);
    M5.Lcd.printf("%7.3f", controls.yaw);

    yPos += 10;
    M5.Lcd.setCursor(0, yPos);
    const uint32_t flipButton = receiver.get_switch(ReceiverAtomJoystick::MOTOR_ON_OFF_SWITCH);
    const uint32_t mode = receiver.get_switch(ReceiverAtomJoystick::MODE_SWITCH);
    const uint32_t altMode = receiver.get_switch(ReceiverAtomJoystick::ALT_MODE_SWITCH);
    M5.Lcd.printf("M%1d%s A%1d F%1d ", static_cast<int>(mode), mode == ReceiverAtomJoystick::MODE_STABLE ? "ST" : "SP", static_cast<int>(altMode), static_cast<int>(flipButton));
}

void ScreenM5::update_80x160(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const
{
    int32_t yPos = 30;
    const bool displayAcc = true;

    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("pi:%5.0f", static_cast<double>(ahrsData.pitch));

    yPos += 10;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("ro:%5.0f", static_cast<double>(ahrsData.roll));

    yPos += 10;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("ya:%5.0f", static_cast<double>(ahrsData.yaw));

    yPos += 10;
    if (displayAcc) {
        M5.Lcd.setCursor(0, yPos);
        M5.Lcd.printf("ax:%5.2f", ahrsData.acc.x);

        yPos += 10;
        M5.Lcd.setCursor(0, yPos);
        M5.Lcd.printf("ay:%5.2f", ahrsData.acc.y);

        yPos += 10;
        M5.Lcd.setCursor(0, yPos);
        M5.Lcd.printf("az:%5.2f", ahrsData.acc.z);
    } else {
        M5.Lcd.setCursor(0, yPos);
        M5.Lcd.printf("gx:%5.0f", ahrsData.gyro_rps.x*RADIANS_TO_DEGREES);

        yPos += 10;
        M5.Lcd.setCursor(0, yPos);
        M5.Lcd.printf("gy:%5.0f", ahrsData.gyro_rps.y*RADIANS_TO_DEGREES);

        M5.Lcd.setCursor(0, yPos);
        M5.Lcd.printf("gz:%5.0f", ahrsData.gyro_rps.z*RADIANS_TO_DEGREES);
    }

    M5.Lcd.setCursor(12, 150);
    const bool motors_is_on = motor_pair_controller.get_motor_mixer().motors_is_on();
    M5.Lcd.print(motors_is_on ? "ON " : "OFF");

    M5.Lcd.setCursor(52, 150);
    //!!M5.Lcd.printf("%2d  ", static_cast<int>(receiver.get_tick_count_delta()));
}

void ScreenM5::update_template_135x240(const ReceiverBase& receiver) const
{
    M5.Lcd.setCursor(0, 0);
    display_eui("M:", receiver.get_my_eui());

    int32_t yPos = 105;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("ax:");

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("ay:");

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("az:");

    yPos += 25;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("T:");

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("R:");

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("P:");

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("Y:");

    M5.Lcd.setCursor(0, 220);
    M5.Lcd.printf("M:");
}

void ScreenM5::update_received_data_135x240(const ReceiverBase& receiver) const
{
    update_received_data_80x160(receiver);
}

void ScreenM5::update_135x240(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const
{
    int32_t yPos = 45;

    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("pi:%5.0f", ahrsData.pitch);
    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("ro:%5.0f", ahrsData.roll);
    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("ya:%5.0f", ahrsData.yaw);

    yPos += 20;
    M5.Lcd.setCursor(36, yPos);
    M5.Lcd.printf("%5.2f", ahrsData.acc.x);
    yPos += 20;
    M5.Lcd.setCursor(36, yPos);
    M5.Lcd.printf("%5.2f", ahrsData.acc.y);
    yPos += 20;
    M5.Lcd.setCursor(36, yPos);
    M5.Lcd.printf("%5.2f", ahrsData.acc.z);

    M5.Lcd.setCursor(18, 220);
    const bool motors_is_on = motor_pair_controller.get_motor_mixer().motors_is_on();
    M5.Lcd.printf(motors_is_on ? "ON " : "OFF");
}

void ScreenM5::update_template_320x240(const ReceiverBase& receiver) const
{
    M5.Lcd.setCursor(0, 0);
    display_eui("MAC:", receiver.get_my_eui());

    int32_t yPos = 115;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("T:");
    M5.Lcd.setCursor(160, yPos);
    M5.Lcd.printf("R:");

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("Y:");
    M5.Lcd.setCursor(160, yPos);
    M5.Lcd.printf("P:");

    yPos += 20;
    M5.Lcd.setCursor(160, yPos);
    M5.Lcd.printf("Ticks");

#if defined(MOTORS_HAVE_ENCODERS)
    yPos = 180;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("meL:");
    M5.Lcd.setCursor(160, yPos);
    M5.Lcd.printf("meR:");

    yPos = 200;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("msL:");
    M5.Lcd.setCursor(160, yPos);
    M5.Lcd.printf("msR:");
    M5.Lcd.setCursor(160, yPos + 20);
    M5.Lcd.printf("RPM:");
#else
    yPos = 190;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("mpL:");
    M5.Lcd.setCursor(160, yPos);
    M5.Lcd.printf("mpR:");
#endif

    M5.Lcd.setCursor(0, 220);
    M5.Lcd.printf("Motors:");
}

void ScreenM5::update_received_data_320x240(const ReceiverBase& receiver) const
{
    if (!_remote_eui_updated) {
        M5.Lcd.setCursor(0, 20);
        display_eui("REM:", receiver.get_primary_peer_eui());
    }

    int32_t yPos = 115;

    M5.Lcd.setCursor(20, yPos);
    const receiver_controls_t controls = receiver.get_controls();
    M5.Lcd.printf("%8.4f", controls.throttle);
    M5.Lcd.setCursor(180, yPos);
    M5.Lcd.printf("%8.4f", controls.roll);

    yPos += 20;
    M5.Lcd.setCursor(20, yPos);
    M5.Lcd.printf("%8.4f", controls.yaw);
    M5.Lcd.setCursor(180, yPos);
    M5.Lcd.printf("%8.4f", controls.pitch);

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    const uint32_t flipButton =receiver.get_switch(ReceiverAtomJoystick::MOTOR_ON_OFF_SWITCH);
    const uint32_t mode = receiver.get_switch(ReceiverAtomJoystick::MODE_SWITCH);
    const uint32_t altMode = receiver.get_switch(ReceiverAtomJoystick::ALT_MODE_SWITCH);
    M5.Lcd.printf("M%1d %s A%1d F%1d ", static_cast<int>(mode), mode == ReceiverAtomJoystick::MODE_STABLE ? "ST" : "SP", static_cast<int>(altMode), static_cast<int>(flipButton));

    M5.Lcd.setCursor(255, yPos);
    M5.Lcd.printf("%3d", static_cast<int>(static_cast<int>(receiver.get_tick_count_delta())));
}

void ScreenM5::update_320x240(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const
{
    int32_t yPos = 45;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("pi:%5.0f ro:%5.0f ya:%5.0f", ahrsData.pitch, ahrsData.roll, ahrsData.yaw);

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("gx:%5.0f gy:%5.0f gz:%5.0f", ahrsData.gyro_rps.x*RADIANS_TO_DEGREES, ahrsData.gyro_rps.y*RADIANS_TO_DEGREES, ahrsData.gyro_rps.z*RADIANS_TO_DEGREES);

    yPos += 20;
    M5.Lcd.setCursor(0, yPos);
    M5.Lcd.printf("ax:%5.2f ay:%5.2f az:%5.2f", ahrsData.acc.x, ahrsData.acc.y, ahrsData.acc.z);

    const motor_pair_controller_telemetry_t mpcTelemetry = motor_pair_controller.get_telemetry_data();
#if defined(MOTORS_HAVE_ENCODERS)
    yPos = 180;
    M5.Lcd.setCursor(48, yPos);
    M5.Lcd.printf("%8d", static_cast<int>(mpcTelemetry.encoder_left));
    M5.Lcd.setCursor(208, yPos);
    M5.Lcd.printf("%8d", static_cast<int>(mpcTelemetry.encoder_right));

    yPos = 200;
    M5.Lcd.setCursor(48, yPos);
    M5.Lcd.printf("%8.0f", static_cast<double>(mpcTelemetry.speed_left_dps));
    M5.Lcd.setCursor(208, yPos);
    M5.Lcd.printf("%8.0f", static_cast<double>(mpcTelemetry.speed_right_dps));
    M5.Lcd.setCursor(208, yPos + 20);
    M5.Lcd.printf("%8.0f", static_cast<double>(std::roundf(mpcTelemetry.speed_dps_filtered*(1.0F/6.0F))));
#else
    yPos = 190;
    M5.Lcd.setCursor(48, yPos);
    M5.Lcd.printf("%8.3f", mpcTelemetry.power_left);
    M5.Lcd.setCursor(208, yPos);
    M5.Lcd.printf("%8.3f", mpcTelemetry.power_right);
#endif

    yPos = 220;
    M5.Lcd.setCursor(85, yPos);
    const bool motors_is_on = motor_pair_controller.get_motor_mixer().motors_is_on();
    M5.Lcd.printf("%s", motors_is_on ? "ON " : "OFF");
}
#pragma GCC diagnostic pop

void ScreenM5::update_template(const ReceiverBase& receiver)
{
    M5.Lcd.fillScreen(TFT_BLACK);

    switch (_screenSize) {
    case SIZE_128x128:
        update_template_128x128(receiver);
        break;
    case SIZE_135x240:
        [[fallthrough]];
    case SIZE_80x160:
        update_template_80x160(receiver);
        break;
    case SIZE_320x240:
        [[fallthrough]];
    default:
        update_template_320x240(receiver);
    }
    _template_is_updated = true;
}

void ScreenM5::update_received_data(const ReceiverBase& receiver)
{
    switch (_screenSize) {
    case SIZE_128x128:
        update_received_data_128x128(receiver);
        break;
    case SIZE_135x240:
        [[fallthrough]];
    case SIZE_80x160:
        update_received_data_80x160(receiver);
        break;
    case SIZE_320x240:
        [[fallthrough]];
    default:
        update_received_data_320x240(receiver);
    }
    _remote_eui_updated = true;
}

void ScreenM5::update_ahrs_data(const ahrs_data_t& ahrsData, const MotorPairController& motor_pair_controller) const
{
    const Quaternion orientation = ahrsData.orientation;
    const TD_AHRS::data_t tdAhrsData {
        .roll = orientation.calculate_pitch_degrees(),
        .pitch = -orientation.calculate_roll_degrees(),
        .yaw = orientation.calculate_yaw_degrees(),
        .gyro_rps = ahrsData.acc_gyro_rps.gyro_rps,
        .acc = ahrsData.acc_gyro_rps.acc,
        .gyro_offset = {},
        .acc_offset = {}
    };
    switch (_screenSize) {
    case SIZE_128x128:
        update_128x128(tdAhrsData, motor_pair_controller);
        break;
    case SIZE_80x160:
        update_80x160(tdAhrsData, motor_pair_controller);
        break;
    case SIZE_135x240:
        update_135x240(tdAhrsData, motor_pair_controller);
        break;
    case SIZE_320x240:
        [[fallthrough]];
    default:
        update_320x240(tdAhrsData, motor_pair_controller);
    }
}

/*!
Update the screen with data from the AHRS and the receiver.
*/
void ScreenM5::update(const AhrsMessageQueue& ahrs_message_queue, const MotorPairController& motor_pair_controller, const ReceiverBase& receiver)
{
    // update the screen with the AHRS data
    if (_screen_mode != ScreenM5::MODE_QRCODE) {
        // update the screen template if it hasn't been updated
        if (_template_is_updated == false) {
            update_template(receiver);
        }
        ahrs_data_t ahrsData;
        ahrs_message_queue.PEEK_AHRS_DATA(ahrsData);
        update_ahrs_data(ahrsData, motor_pair_controller);
        if (is_new_receiver_packet_available()) {
            clearnew_receiver_packet_available();
            // update the screen with data received from the receiver
            update_received_data(receiver);
        }
    }
}
