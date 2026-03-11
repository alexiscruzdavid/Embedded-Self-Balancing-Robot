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

struct failsafe_config_t {
    uint16_t throttle_pwm;
    uint16_t throttle_low_delay_deciseconds;
    uint16_t recovery_delay_deciseconds;
    uint16_t delay_deciseconds;
    uint16_t landing_time_seconds;
    uint8_t procedure;
    uint8_t switch_mode;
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
        uint32_t tick_count_loss_detected_threshold;
        uint32_t tick_count_switch_off_threshold;
    };
public:
    virtual void update_controls(uint32_t tick_count, const ReceiverBase& receiver, receiver_context_t& ctx) override;

    virtual void check_failsafe(uint32_t tick_count, receiver_context_t& ctx) override;
    const failsafe_config_t& get_failsafe_config() const { return _failsafe_config; }
    failsafe_phase_e get_failsafe_phase() const { return _failsafe.phase; }

    static float map_stick(float stick, float alpha);
private:
    int32_t _on_off_switch_pressed {false}; // on/off switch debouncing
    // failsafe handling
    failsafe_config_t _failsafe_config {};
    failsafe_t _failsafe {
        .phase = FAILSAFE_SWITCH_OFF, //initialized FAILSAFE_SWITCH_OFF, so the motors won't turn off if the transmitter hasn't been turned on yet.
        .tick_count = 0,
        .tick_count_loss_detected_threshold = 1500,
        .tick_count_switch_off_threshold = 5000
    };
    const float _roll_max_angle_degrees {45.0F};
    const float _pitch_max_angle_degrees {20.0F};
};