#include "blackbox_callbacks.h"

#include "cockpit.h"
#include "motor_pair_controller.h"

#include <ahrs.h>
#include <ahrs_message_queue.h>
#include <blackbox.h>
#include <cmath>
#include <receiver_base.h>


bool BlackboxCallbacks::is_armed(const blackbox_context_t& ctx) const
{
    // ARMING_FLAG(ARMED)
    return ctx.motor_pair_controller.motors_is_on();
}

bool BlackboxCallbacks::are_motors_running(const blackbox_context_t& ctx) const
{
    return ctx.motor_pair_controller.motors_is_on();
}

bool BlackboxCallbacks::is_blackbox_mode_active(const blackbox_context_t& ctx) const
{
    (void)ctx;
    // IS_RC_MODE_ACTIVE(BOX_BLACKBOX)
    return true;
};

bool BlackboxCallbacks::is_blackbox_mode_activation_condition_present(const blackbox_context_t& ctx) const
{
    (void)ctx;
    //isModeActivationConditionPresent(BOX_BLACKBOX);
    return true;
}

uint32_t BlackboxCallbacks::get_arming_beep_time_microseconds(const blackbox_context_t& ctx) const
{
    (void)ctx;
    return 0;
}

uint32_t BlackboxCallbacks::rc_mode_activation_mask(const blackbox_context_t& ctx) const
{
    (void)ctx;
    return 0;
}

void BlackboxCallbacks::load_gps_state(blackbox_gps_state_t& gps_state, const blackbox_context_t& ctx)
{
    (void)gps_state;
    (void)ctx;
}

bool BlackboxCallbacks::is_blackbox_erase_mode_active(const blackbox_context_t& ctx) const
{
    (void)ctx;
    return false;
}

void BlackboxCallbacks::beep(const blackbox_context_t& ctx) const
{
    (void)ctx;
}

void BlackboxCallbacks::load_slow_state(blackbox_slow_state_t& slow_state, const blackbox_context_t& ctx)
{
    //memcpy(&slow->flightModeFlags, &_rcModeActivationMask, sizeof(slow->flightModeFlags)); //was flightModeFlags;
    slow_state.flight_mode_flags = 0;//!!ctx.motor_pair_controller.getFlightModeFlags();
    slow_state.state_flags = 0; // this is GPS state
    slow_state.failsafe_phase = static_cast<uint8_t>(ctx.cockpit.get_failsafe_phase());
    //slow_state.rxSignalReceived = _receiver.isRxReceivingSignal();
    slow_state.rx_signal_received = (slow_state.failsafe_phase == Cockpit::FAILSAFE_IDLE);
    slow_state.rx_flight_channel_is_valid = (slow_state.failsafe_phase == Cockpit::FAILSAFE_IDLE);
}

void BlackboxCallbacks::load_main_state(blackbox_main_state_t& main_state, uint32_t current_time_us, const blackbox_context_t& ctx)
{
    (void)current_time_us;

    const ahrs_data_t ahrs_data = ctx.ahrs_message_queue.get_received_ahrs_data();

// NOLINTBEGIN(cppcoreguidelines-pro-bounds-constant-array-index)

    static constexpr float RADIANS_TO_DEGREES {180.0F / static_cast<float>(M_PI)};
    static constexpr float GYRO_SCALE {RADIANS_TO_DEGREES * 10.0F};

    main_state.gyro_adc[0] = static_cast<int16_t>(std::lroundf(ahrs_data.acc_gyro_rps.gyro_rps.x * GYRO_SCALE));
    main_state.gyro_adc[1] = static_cast<int16_t>(std::lroundf(ahrs_data.acc_gyro_rps.gyro_rps.y * GYRO_SCALE));
    main_state.gyro_adc[2] = static_cast<int16_t>(std::lroundf(ahrs_data.acc_gyro_rps.gyro_rps.z * GYRO_SCALE));
    main_state.gyro_unfiltered[0] = static_cast<int16_t>(std::lroundf(ahrs_data.gyro_rps_unfiltered.x * GYRO_SCALE));
    main_state.gyro_unfiltered[1] = static_cast<int16_t>(std::lroundf(ahrs_data.gyro_rps_unfiltered.y * GYRO_SCALE));
    main_state.gyro_unfiltered[2] = static_cast<int16_t>(std::lroundf(ahrs_data.gyro_rps_unfiltered.z * GYRO_SCALE));
    // just truncate for acc
    main_state.acc_adc[0] = static_cast<int16_t>(ahrs_data.acc_gyro_rps.acc.x * 4096);
    main_state.acc_adc[1] = static_cast<int16_t>(ahrs_data.acc_gyro_rps.acc.y * 4096);
    main_state.acc_adc[2] = static_cast<int16_t>(ahrs_data.acc_gyro_rps.acc.z * 4096);

    for (int ii = 0; ii < blackbox_main_state_t::XYZ_AXIS_COUNT; ++ii) {
        const auto pid_index = static_cast<MotorPairController::pid_index_e>(ii);
        const PidController& pid = ctx.motor_pair_controller.get_pid(pid_index);
        const pid_error_t pid_error = pid.get_error();
        main_state.axis_pid_p[ii] = static_cast<int32_t>(std::lroundf(pid_error.p));
        main_state.axis_pid_i[ii] = static_cast<int32_t>(std::lroundf(pid_error.i));
        main_state.axis_pid_d[ii] = static_cast<int32_t>(std::lroundf(pid_error.d));
        main_state.axis_pid_s[ii] = static_cast<int32_t>(std::lroundf(pid_error.s));
        main_state.axis_pid_k[ii] = static_cast<int32_t>(std::lroundf(pid_error.k));
        main_state.setpoint[ii] = static_cast<int16_t>(std::lroundf(pid.get_setpoint()));
#if defined(USE_MAG)
        main_state.mag_adc[ii] = static_cast<int16_t>(mag.mag_adc.v[ii]);
#endif
    }

    // interval [1000,2000] for THROTTLE and [-500,+500] for ROLL/PITCH/YAW
    const receiver_controls_pwm_t controls = ctx.receiver.get_controls_pwm(); // returns controls in range [1000, 2000]
    main_state.rc_command[0] = static_cast<int16_t>(controls.roll - ReceiverBase::CHANNEL_MIDDLE);
    main_state.rc_command[1] = static_cast<int16_t>(controls.pitch - ReceiverBase::CHANNEL_MIDDLE);
    main_state.rc_command[2] = static_cast<int16_t>(controls.yaw - ReceiverBase::CHANNEL_MIDDLE);
    main_state.rc_command[3] = static_cast<int16_t>(controls.throttle);

    // log the final throttle value used in the mixer
    main_state.setpoint[3] = static_cast<int16_t>(ctx.motor_pair_controller.get_motor_mixer().get_throttle_command() * 1000.0F);

    for (int ii = 0; ii < blackbox_main_state_t::DEBUG_VALUE_COUNT; ++ii) {
        main_state.debug[ii] = static_cast<uint16_t>(ctx.ahrs.get_time_checks_microseconds(ii));
    }
    const motor_pair_controller_telemetry_t telemetry = ctx.motor_pair_controller.get_telemetry_data();
    main_state.motor[0] = static_cast<int16_t>(std::lroundf(telemetry.power_left));
    main_state.motor[1] = static_cast<int16_t>(telemetry.power_right);

    constexpr float DPS_TO_RPM = 60.0F / 360.0F;
    main_state.erpm[0] = static_cast<int16_t>(std::lroundf(telemetry.speed_left_dps * DPS_TO_RPM));
    main_state.erpm[1] = static_cast<int16_t>(std::lroundf(telemetry.speed_right_dps * DPS_TO_RPM));

    main_state.vbat_latest = 0; //getBatteryVoltageLatest();
    main_state.amperage_latest = 0; //getAmperageLatest();

#if defined(USE_BARO)
    main_state.baroAlt = baro.altitude;
#endif

#if defined(USE_RANGEFINDER)
    // Store the raw sonar value without applying tilt correction
    main_state.surfaceRaw = rangefinderGetLatestAltitude();
#endif

    main_state.rssi = 0;//getRssi();

#if defined(USE_SERVOS)
    for (unsigned i = 0; i < ARRAYLEN(main_state.servo); i++) {
        main_state.servo[i] = servo[i];
    }
#endif
// NOLINTEND(cppcoreguidelines-pro-bounds-constant-array-index)
}
