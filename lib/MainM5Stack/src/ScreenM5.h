#pragma once

#include <receiver_base.h>
#include <screen_base.h>
#include <sv_telemetry_data.h>

struct ahrs_data_t;


class ScreenM5 : public ScreenBase {
public:
    enum screen_size_e {
        SIZE_128x128,
        SIZE_80x160,
        SIZE_135x240,
        SIZE_320x240,
        SIZE_200x200,
        SIZE_540x960
    };
    enum mode_e { MODE_NORMAL = 1, MODE_INVERTED = 3, MODE_QRCODE = 5 };
    ScreenM5();
private:
    // ScreenM5 is not copyable or moveable
    ScreenM5(const ScreenM5&) = delete;
    ScreenM5& operator=(const ScreenM5&) = delete;
    ScreenM5(ScreenM5&&) = delete;
    ScreenM5& operator=(ScreenM5&&) = delete;
public:
    inline screen_size_e get_screen_size() const { return _screenSize; }

    virtual void next_screen_mode() override;
    virtual void update(const AhrsMessageQueue& ahrs_message_queue, const MotorPairController& motor_pair_controller, const ReceiverBase& receiver) override;
    virtual void update_template(const ReceiverBase& receiver) override;
private:
    void setScreenMode(mode_e screenMode);
    inline mode_e getScreenMode() const { return _screenMode; }
    screen_size_e screenSize();

    void update_template_128x128(const ReceiverBase& receiver) const;
    void updateReceivedData_128x128(const ReceiverBase& receiver) const;
    void update_128x128(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const; // M5Atom

    void update_template_80x160(const ReceiverBase& receiver) const;
    void updateReceivedData_80x160(const ReceiverBase& receiver) const;
    void update_80x160(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const; // M5StickC

    void update_template_135x240(const ReceiverBase& receiver) const;
    void updateReceivedData_135x240(const ReceiverBase& receiver) const;
    void update_135x240(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const; // M5StickC Plus

    void update_template_320x240(const ReceiverBase& receiver) const;
    void updateReceivedData_320x240(const ReceiverBase& receiver) const;
    void update_320x240(const TD_AHRS::data_t& ahrsData, const MotorPairController& motor_pair_controller) const; // MCore

    void updateReceivedData(const ReceiverBase& receiver);
    void updateAHRS_Data(const ahrs_data_t& ahrsData, const MotorPairController& motor_pair_controller) const;

    static void display_eui(const char* prompt, const ReceiverBase::EUI_48_t& eui);
    static void display_eui_compact(const char* prompt, const ReceiverBase::EUI_48_t& eui);
private:
    screen_size_e _screenSize {SIZE_320x240};
    mode_e _screenMode {MODE_NORMAL};
    int _screenRotationOffset {0};
};
