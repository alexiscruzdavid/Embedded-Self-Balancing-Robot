#include "backchannel_sbr.h"
#include "non_volatile_storage.h"
#include "sbr_telemetry.h"

#include <ahrs_message_queue.h>

#include <ahrs.h>
//#define USE_DEBUG_PRINTF_BACKCHANNEL
#if defined(USE_DEBUG_PRINTF_BACKCHANNEL)
#include <HardwareSerial.h>
#endif
#include <receiver_base.h>
#include <sv_telemetry.h>
#include <sv_telemetry_data.h>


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
    //Serial.printf("    packetSetOffset type:%d, len:%d value:%d, type:%d\r\n", packet.type, packet.len, packet.set_type, packet.value);
    switch (packet.set_type) {
    case CommandPacketSetOffset::SAVE_GYRO_OFFSET: {
        ctx.nvs.storeGyroOffset(ctx.ahrs.get_gyro_offset());
        break;
    }
    case CommandPacketSetOffset::SAVE_ACC_OFFSET: {
        ctx.nvs.storeAccOffset(ctx.ahrs.get_acc_offset());
        break;
    }
    default:
#if defined(USE_DEBUG_PRINTF_BACKCHANNEL)
        Serial.printf("Backchannel::packetSetOffset invalid itemIndex:%d\r\n", packet.set_type);
#endif
        return false;
    }

    return true;
}

bool BackchannelSBR::packet_control(backchannel_context_t& ctx, const CommandPacketControl& packet)
{
    //Serial.printf("    packetControl type:%d, len:%d, value:%d\r\n", packet.type, packet.len, packet.value);
    switch (packet.control) {
    case CommandPacketControl::MOTORS_SWITCH_OFF:
        ctx.motor_pair_controller.motorsSwitchOff();
        return true;
        break;
    case CommandPacketControl::MOTORS_SWITCH_ON:
        ctx.motor_pair_controller.motorsSwitchOn();
        return true;
        break;
    case CommandPacketControl::RESET:
        ctx.motor_pair_controller.motorsResetAllEncoders();
        return true;
        break;
    case CommandPacketControl::SET_MODE:
        ctx.motor_pair_controller.setControlMode(static_cast<MotorPairController::control_mode_e>(packet.value));
        return true;
        break;
    case CommandPacketControl::SET_PID_PROFILE:
        return false; // not implemented
    case CommandPacketControl::SET_RATES_PROFILE:
        return false; // not implemented
        break;
    default:
        // do nothing
        break;
    } // end switch
    return false;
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
        ctx.motor_pair_controller.setPitchBalanceAngleDegrees(packet.f0);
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
        //!!_preferences.putPID(ctx.motor_pair_controller.get_pid_Name(pid_index), ctx.motor_pair_controller.get_pid_Constants(pid_index));
        ctx.nvs.storePID(ctx.motor_pair_controller.get_pid_msp(pid_index), pid_index);
        return true;
    case CommandPacketSetPid::RESET_PID:
        //!!_preferences.putPID(ctx.motor_pair_controller.get_pid_Name(pid_index), pid_constants_t { SV_Preferences::NOT_SET, SV_Preferences::NOT_SET, SV_Preferences::NOT_SET, SV_Preferences::NOT_SET, SV_Preferences::NOT_SET });
        ctx.nvs.reset_pid(pid_index);
        return true;
    case CommandPacketSetPid::SAVE_PITCH_BALANCE_ANGLE:
        // Save the balance angel, the value of packet.pid_index is ignored.
        //!!_preferences.putFloat(ctx.motor_pair_controller.getBalanceAngleName(), ctx.motor_pair_controller.getPitchBalanceAngleDegrees());
        ctx.nvs.storeBalanceAngle(ctx.motor_pair_controller.getPitchBalanceAngleDegrees());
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
            ctx.motor_pair_controller.getControlMode(),
            ctx.motor_pair_controller.getPitchBalanceAngleDegrees(),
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
    // intercept REQUEST_AHRS_DATA to add additional information
    if (_request_type == CommandPacketRequestData::REQUEST_AHRS_DATA) {
        // intercept an AHRS_DATA request to replace roll and pitch values
        ahrs_data_t ahrsData;
        ctx.ahrs_message_queue.PEEK_AHRS_DATA(ahrsData);
        const size_t len = pack_telemetry_data_ahrs(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number, ctx.ahrs, ahrsData);
        TD_AHRS* td = reinterpret_cast<TD_AHRS*>(_transmit_data_buffer_ptr); // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast,hicpp-use-auto,modernize-use-auto)
        // AHRS orientation assumes (as is conventional) that roll is around the Y-axis, so convert.
        const Quaternion orientationENU = ahrsData.orientation;
        td->data.roll = orientationENU.calculate_pitch_degrees(),
        td->data.pitch = orientationENU.calculate_roll_degrees(),
        td->data.yaw = orientationENU.calculate_yaw_degrees(),
        send_data(_transmit_data_buffer_ptr, len);
        return true;
    }

    switch (_request_type) {
    case CommandPacketRequestData::REQUEST_PID_DATA: {
        const size_t len = pack_telemetry_data_pid(
            _transmit_data_buffer_ptr,
            _telemetry_id,
            _sequence_number,
            ctx.motor_pair_controller,
            0, // PID profile
            ctx.motor_pair_controller.getControlMode(),
            ctx.motor_pair_controller.getPitchBalanceAngleDegrees(),
            0.0F
        );
        //Serial.printf("KP: %d, %f, sc:%f\r\n", td->data.pids[MotorPairController::PITCH_ANGLE_DEGREES].kp, motorPairController.get_pid_Constants(MotorPairController::PITCH_ANGLE_DEGREES).kp, motorPairController.getScaleFactors()[MotorPairController::PITCH_ANGLE_DEGREES].kp);
        //Serial.printf("pidLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        _request_type = CommandPacketRequestData::NO_REQUEST; // reset _request_type to NO_REQUEST, since REQUEST_PID_DATA is a one shot, as response to keypress
        break;
    }
    case CommandPacketRequestData::REQUEST_VEHICLE_CONTROLLER_DATA: {
        const size_t len = pack_telemetry_data_mpc(_transmit_data_buffer_ptr, _telemetry_id, _sequence_number, ctx.motor_pair_controller);
        //Serial.printf("mpcLen:%d\r\n", len);
        send_data(_transmit_data_buffer_ptr, len);
        break;
    }
#if false
    case CommandPacketRequestData::REQUEST_MSP_DATA: {
        const size_t len = pack_telemetry_data_msp(_transmit_data_buffer_ptr, _telemetryID, _sequence_number, _msp, subCommand);
        if (len <= ESP_NOW_MAX_DATA_LEN) {
            send_data(_transmit_data_buffer_ptr, len);
        }
        break;
    }
#endif
    default:
        return false;
    } // end switch
    return true;
}
