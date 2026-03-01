#pragma once

#include <cockpit_base.h>

#include <array>
#include <cstddef>
#include <cstdint>

class MotorPairController;
class MotorMixerBase;

struct receiver_context_t {
    MotorPairController& motor_pair_controller;
    ReceiverBase& receiver;
};


class Cockpit : public CockpitBase {
public:
    Cockpit() = default;
public:
    enum failsafe_phase_e {
        FAILSAFE_SWITCH_OFF = 0,
        FAILSAFE_IDLE,
        FAILSAFE_RX_LOSS_DETECTED,
    };
    struct failsafe_t {
        failsafe_phase_e phase;
        uint32_t tick_count; //<! failsafe counter, so the vehicle doesn't run away if it looses contact with the transmitter (for example by going out of range)
        uint32_t tick_countLossDetectedThreshold;
        uint32_t tick_countSwitchOffThreshold;
    };
    struct failsafe_config_t {
        uint16_t throttle_pwm;
        uint16_t throttle_low_delay_deciseconds;
        uint16_t recovery_delay_deciseconds;
        uint16_t delay_deciseconds;
        uint16_t landing_time_seconds;
        uint8_t procedure;
        uint8_t switch_mode;
    };
public:
    virtual void update_controls(uint32_t tick_count, const ReceiverBase& receiver, receiver_context_t& ctx) override;

    virtual void check_failsafe(uint32_t tick_count, receiver_context_t& ctx) override;
    const failsafe_config_t& getFailsafeConfig() const { return _failsafeConfig; }
    failsafe_phase_e getFailsafePhase() const { return _failsafe.phase; }

    static float mapStick(float stick, float alpha);
private:
    int32_t _onOffSwitchPressed {false}; // on/off switch debouncing
    // failsafe handling
    failsafe_config_t _failsafeConfig {};
    failsafe_t _failsafe {
        .phase = FAILSAFE_SWITCH_OFF, //initialized FAILSAFE_SWITCH_OFF, so the motors won't turn off if the transmitter hasn't been turned on yet.
        .tick_count = 0,
        .tick_countLossDetectedThreshold = 1500,
        .tick_countSwitchOffThreshold = 5000
    };
    const float _rollMaxAngleDegrees {45.0F};
    const float _pitchMaxAngleDegrees {20.0F};
};