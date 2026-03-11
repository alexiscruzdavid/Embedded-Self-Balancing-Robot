#include "backchannel_sbr.h"
#include "non_volatile_storage.h"
#include "sbr_telemetry.h"

//#define USE_DEBUG_PRINTF_BACKCHANNEL
#if defined(USE_DEBUG_PRINTF_BACKCHANNEL)
#include <HardwareSerial.h>
#endif

#include <ahrs.h>
#include <ahrs_message_queue.h>
#include <backchannel_transceiver_base.h>
#include <debug.h>
#include <receiver_base.h>
#include <receiver_telemetry.h>
#include <sv_telemetry.h>
#include <sv_telemetry_data.h>
#include <task_base.h>


BackchannelSBR::BackchannelSBR(BackchannelTransceiverBase& backchannelTransceiver, const uint8_t* backchannel_mac_address, const uint8_t* my_mac_address) : 
    BackchannelBase(backchannelTransceiver, backchannel_mac_address, my_mac_address)
{
#if !defined(ESP_NOW_MAX_DATA_LEN)
#define ESP_NOW_MAX_DATA_LEN (250)
#endif
    static_assert(sizeof(TD_MPC) <= ESP_NOW_MAX_DATA_LEN); // 124
    static_assert(sizeof(TD_SBR_PID) <= ESP_NOW_MAX_DATA_LEN); // 96
}

bool BackchannelSBR::packet_set_offset(backchannel_context_t& ctx, const CommandPacketSetOffset& packet)
{
    xyz_t gyro_offset = ctx.ahrs.get_gyro_offset_mapped();
    xyz_t acc_offset = ctx.ahrs.get_acc_offset_mapped();

#if defined(USE_DEBUG_PRINTF_BACKCHANNEL)
    //Serial.printf("    packet_set_offset itype:%d, len:%d value:%d, type:%d\r\n", packet.type, packet.len, packet.value, packet.type);
#endif
    switch (packet.set_type) {
    case CommandPacketSetOffset::SET_GYRO_OFFSET_X:
        gyro_offset.x = packet.value;
        ctx.ahrs.set_gyro_offset_mapped(gyro_offset);
        return true;
    case CommandPacketSetOffset::SET_GYRO_OFFSET_Y:
        gyro_offset.y = packet.value;
        ctx.ahrs.set_gyro_offset_mapped(gyro_offset);
        return true;
    case CommandPacketSetOffset::SET_GYRO_OFFSET_Z:
        gyro_offset.z = packet.value;
        ctx.ahrs.set_gyro_offset_mapped(gyro_offset);
        return true;
    case CommandPacketSetOffset::SET_ACC_OFFSET_X:
        acc_offset.x = packet.value;
        ctx.ahrs.set_acc_offset_mapped(acc_offset);
        return true;
    case CommandPacketSetOffset::SET_ACC_OFFSET_Y:
        acc_offset.y = packet.value;
        ctx.ahrs.set_acc_offset_mapped(acc_offset);
        return true;
    case CommandPacketSetOffset::SET_ACC_OFFSET_Z:
        acc_offset.z = packet.value;
        ctx.ahrs.set_acc_offset_mapped(acc_offset);
        return true;
    case CommandPacketSetOffset::SAVE_GYRO_OFFSET: {
        ctx.nvs.store_gyro_offset(ctx.ahrs.get_gyro_offset());
        return true;
    }
    case CommandPacketSetOffset::SAVE_ACC_OFFSET: {
        ctx.nvs.store_acc_offset(ctx.ahrs.get_acc_offset());
        return true;
    }
    default:
#if defined(USE_DEBUG_PRINTF_BACKCHANNEL)
        Serial.printf("Backchannel::packet_set_offset invalid item_index:%d\r\n", packet.set_type);
#endif
        return false;
    }
}

bool BackchannelSBR::packet_control(backchannel_context_t& ctx, const CommandPacketControl& packet)
{
    //Serial.printf("    packetControl type:%d, len:%d, value:%d\r\n", packet.type, packet.len, packet.value);
    switch (packet.control) {
    case CommandPacketControl::MOTORS_SWITCH_OFF:
        ctx.motor_pair_controller.motors_switch_off();
        return true;
    case CommandPacketControl::MOTORS_SWITCH_ON:
        ctx.motor_pair_controller.motors_switch_on();
        return true;
    case CommandPacketControl::RESET:
        ctx.motor_pair_controller.motors_reset_all_encoders();
        return true;
    case CommandPacketControl::SET_MODE:
        ctx.motor_pair_controller.set_control_mode(static_cast<MotorPairController::control_mode_e>(packet.value));
        return true;
    case CommandPacketControl::SET_PID_PROFILE:
        return false; // not implemented
    case CommandPacketControl::SET_RATES_PROFILE:
        return false; // not implemented
    case CommandPacketControl::SET_DEBUG_MODE:
        ctx.debug.set_mode(packet.value);
        return true;
    default:
        // do nothing
        return false;
    } // end switch
}

bool BackchannelSBR::packet_set_pid(backchannel_context_t& ctx, const CommandPacketSetPid& packet)
{
    //Serial.printf("    packetSet_pid type:%d, len:%d, pid_index:%d set_type:%d value:%3d f0:%f\r\n", packet.type, packet.len, packet.pid_index, packet.set_type, packet.value, packet.f0);

    static_assert(static_cast<int>(TD_PID::MAX_PID_COUNT) >= static_cast<int>(MotorPairController::PID_COUNT));

    const auto pid_index = static_cast<MotorPairController::pid_index_e>(packet.pid_index);
    if (pid_index >= MotorPairController::PID_COUNT) {
        //Serial.printf("Backchannel::packetSet_pid invalid pid_index:%d\r\n", packet.pid_index);
        return false;
    }

    bool transmit = false;
    switch (packet.set_type) {
    case CommandPacketSetPid::SET_P:
        ctx.motor_pair_controller.set_pid_P_MSP(pid_index, packet.value);
        transmit = true;
        break;
    case CommandPacketSetPid::SET_I:
        ctx.motor_pair_controller.set_pid_I_MSP(pid_index, packet.value);
        transmit = true;
        break;
    case CommandPacketSetPid::SET_D:
        ctx.motor_pair_controller.set_pid_D_MSP(pid_index, packet.value);
        transmit = true;
        break;
    case CommandPacketSetPid::SET_S:
        ctx.motor_pair_controller.set_pid_S_MSP(pid_index, packet.value);
        transmit = true;
        break;
    case CommandPacketSetPid::SET_K:
        ctx.motor_pair_controller.set_pid_K_MSP(pid_index, packet.value);
        transmit = true;
        break;
    case CommandPacketSetPid::SET_SETPOINT:
        ctx.motor_pair_controller.set_pid_setpoint(pid_index, packet.f0);
        transmit = true;
        break;
    case CommandPacketSetPid::SET_PITCH_BALANCE_ANGLE:
        // Set the balance angle, the value of packet.pid_index is ignored.
        ctx.motor_pair_controller.setPitch_balance_angle_degrees(packet.f0);
        transmit = true;
        break;
    case CommandPacketSetPid::SAVE_P: // NOLINT(bugprone-branch-clone)
        [[fallthrough]];
    case CommandPacketSetPid::SAVE_I:
        [[fallthrough]];
    case CommandPacketSetPid::SAVE_D:
        [[fallthrough]];
    case CommandPacketSetPid::SAVE_S:
        [[fallthrough]];
    case CommandPacketSetPid::SAVE_K:
        //Serial.printf("Saved PID packetType:%d pid_index:%d set_type:%d\r\n", packet.type, packet.pid_index, packet.set_type);
        // Currently we don't save individual PID constants: if any save request is received we save all the PID constants.
        //!!_preferences.putPID(ctx.motor_pair_controller.get_pid_Name(pid_index), ctx.motor_pair_controller.get_pid_constants(pid_index));
        ctx.nvs.store_pid(ctx.motor_pair_controller.get_pid_msp(pid_index), pid_index);
        return true;
    case CommandPacketSetPid::RESET_PID:
        //!!_preferences.putPID(ctx.motor_pair_controller.get_pid_Name(pid_index), pid_constants_t { SV_Preferences::NOT_SET, SV_Preferences::NOT_SET, SV_Preferences::NOT_SET, SV_Preferences::NOT_SET, SV_Preferences::NOT_SET });
        ctx.nvs.reset_pid(pid_index);
        return true;
    case CommandPacketSetPid::SAVE_PITCH_BALANCE_ANGLE:
        // Save the balance angel, the value of packet.pid_index is ignored.
        //!!_preferences.putFloat(ctx.motor_pair_controller.get_balance_angleName(), ctx.motor_pair_controller.getPitch_balance_angle_degrees());
        ctx.nvs.store_balance_angle(ctx.motor_pair_controller.getPitch_balance_angle_degrees());
        return true;
    default:
        //Serial.printf("Backchannel::packetSet_pid invalid set_type:%d\r\n", packet.pid_index);
        break;
    }

    if (transmit) {
        // send back the new data for display
        const size_t len = pack_telemetry_data_pid(
            _transmit_data_buffer_ptr,
            _telemetry_id,
            _sequence_number,
            ctx.motor_pair_controller,
            0, // PID profile
            ctx.motor_pair_controller.get_control_mode(),
            ctx.motor_pair_controller.getPitch_balance_angle_degrees(),
            0.0F
        );
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
    return false;
}

bool BackchannelSBR::send_packet(backchannel_context_t& ctx, uint8_t sub_command)
{
    (void)sub_command;
#if defined(USE_DEBUG_PRINTF_BACKCHANNEL)
    if (_request_type != CommandPacketRequestData::NO_REQUEST) {
        //Serial.printf("SBR sendPacket requestType:%d, subCommand:%d\r\n", _request_type, subCommand);
    }
#endif
    switch (_request_type) {
    case CommandPacketRequestData::NO_REQUEST: {
        return false;
    }
    case CommandPacketRequestData::REQUEST_STOP_SENDING_DATA: {
        // send a minimal packet so the client can reset its screen
        const size_t len = pack_telemetry_data_minimal(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number);
        send_data(_transmit_data_buffer_ptr, len);
        // set _request_type to NO_REQUEST so no further data sent
        _request_type = CommandPacketRequestData::NO_REQUEST;
        return true;
    }
    case CommandPacketRequestData::REQUEST_TASK_INTERVAL_DATA: {
        const size_t len = pack_telemetry_data_task_intervals(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number,
            *ctx.ahrs.get_task(),
            *ctx.motor_pair_controller.get_task(),
            ctx.dashboard_task ?  ctx.dashboard_task->get_tick_count_delta() : 0,
            _backchannel_transceiver.get_tick_count_delta_and_reset()
        );
        //Serial.printf("tiLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
#if defined(USE_FLIGHT_CONTROLLER_TIME_CHECKS)
    case CommandPacketRequestData::REQUEST_TASK_INTERVAL_EXTENDED_DATA: {
        // intercept AHRS_DATA request add additional timing information
        const size_t len = pack_telemetry_data_task_intervals_extended(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number,
            ctx.ahrs,
            ctx.flight_controller,
            ctx.main_task ? ctx.main_task->get_tick_count_delta() : 0,
            _backchannel_transceiver.get_tick_count_delta_and_reset(),
            static_cast<uint32_t>(ctx.receiver.get_dropped_packet_count_delta())
        );
        // use empty slots to add additional time checks
        // timings [0-3] are set in AHRS readIMUandUpdateOrientation(), timings [4-7] are free to use
        auto* td = reinterpret_cast<TD_TASK_INTERVALS_EXTENDED*>(_transmit_data_buffer_ptr); // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast)
        td->data.ahrsTimeChecksMicroseconds[4] = ctx.flight_controller.get_time_checks_microseconds(0);
        td->data.ahrsTimeChecksMicroseconds[5] = ctx.flight_controller.get_time_checks_microseconds(1);
        td->data.ahrsTimeChecksMicroseconds[6] = ctx.flight_controller.get_time_checks_microseconds(2);
        td->data.ahrsTimeChecksMicroseconds[7] = ctx.flight_controller.get_time_checks_microseconds(3);
        //Serial.printf("tiLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
#endif
#if !defined(FRAMEWORK_TEST)
    case CommandPacketRequestData::REQUEST_AHRS_DATA: {
        // intercept AHRS_DATA request to replace roll and pitch values
        ahrs_data_t ahrsData {};
        ctx.ahrs_message_queue.PEEK_AHRS_DATA(ahrsData);
        const size_t len = pack_telemetry_data_ahrs(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number, ctx.ahrs, ahrsData);
        auto* td = reinterpret_cast<TD_AHRS*>(_transmit_data_buffer_ptr); // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast)
        // convert from ENU to NED
        const Quaternion orientationENU = ahrsData.orientation;
        td->data.roll = -orientationENU.calculate_pitch_degrees(),
        td->data.pitch = orientationENU.calculate_roll_degrees(),
        td->data.yaw = orientationENU.calculate_yaw_degrees(),
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
#endif
    case CommandPacketRequestData::REQUEST_RECEIVER_DATA: {
        const size_t len = pack_telemetry_data_receiver(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number, ctx.receiver);
        //Serial.printf("receiverLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
    case CommandPacketRequestData::REQUEST_PID_DATA: {
        const size_t len = pack_telemetry_data_pid(
            _transmit_data_buffer_ptr,
            _telemetry_id,
            _sequence_number,
            ctx.motor_pair_controller,
            0, // PID profile
            ctx.motor_pair_controller.get_control_mode(),
            ctx.motor_pair_controller.getPitch_balance_angle_degrees(),
            0.0F
        );
        //Serial.printf("KP: %d, %f, sc:%f\r\n", td->data.pids[MotorPairController::PITCH_ANGLE_DEGREES].kp, motor_pair_controller.get_pid_constants(MotorPairController::PITCH_ANGLE_DEGREES).kp, motor_pair_controller.getScaleFactors()[MotorPairController::PITCH_ANGLE_DEGREES].kp);
        //Serial.printf("pidLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        _request_type = CommandPacketRequestData::NO_REQUEST; // reset _request_type to NO_REQUEST, since REQUEST_PID_DATA is a one shot, as response to keypress
        return true;
    }
    case CommandPacketRequestData::REQUEST_PID_ERROR_DATA: {
        const size_t len = pack_telemetry_data_pid_outputs(
            _transmit_data_buffer_ptr,
            _telemetry_id,
            _sequence_number,
            ctx.motor_pair_controller,
            0, //ctx.nvs.get_current_pid_profile_index(),
            ctx.motor_pair_controller.get_control_mode()
        );
        //Serial.printf("vcLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
    case CommandPacketRequestData::REQUEST_VEHICLE_CONTROLLER_DATA: {
        const size_t len = pack_telemetry_data_mpc(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number, ctx.motor_pair_controller);
        //Serial.printf("mpcLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
#if false
    case CommandPacketRequestData::REQUEST_DEBUG_DATA: {
        const size_t len = pack_telemetry_data_debug(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number, ctx.debug);
        //Serial.printf("debugLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }
    case CommandPacketRequestData::REQUEST_MSP_DATA: {
        if (ctx.msp && ctx.msp_context) {
            const size_t len = pack_telemetry_data_msp(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number, *ctx.msp_context, *ctx.msp, sub_command);
            if (len <= ESP_NOW_MAX_DATA_LEN) {
                send_data(_transmit_data_buffer_ptr, len);
            }
        }
        return true;
    }
#endif
    default:
        return false;
    } // end switch
}
