#pragma once

#include <backchannel_base.h>

class Ahrs;
class AhrsMessageQueue;
class Debug;
class MotorPairController;
class Motor_mixerBase;
class NonVolatileStorage;
class ReceiverBase;
class TaskBase;

struct backchannel_context_t {
    Ahrs& ahrs;
    const AhrsMessageQueue& ahrs_message_queue;
    MotorPairController& motor_pair_controller;
  //  Motor_mixerBase& motor_mixer;
    ReceiverBase& receiver;
    Debug& debug;
    const TaskBase* dashboard_task;
    NonVolatileStorage& nvs;
};


/*!
Backchannel for Self Balancing Robot.
*/
class BackchannelSBR : public BackchannelBase {
public:
    BackchannelSBR(
        BackchannelTransceiverBase& backchannelTransceiver,
        const uint8_t* backchannel_mac_address,
        const uint8_t* my_mac_address
    );
public:
    virtual bool send_packet(backchannel_context_t& ctx, uint8_t sub_command) override;
protected:
    virtual bool packet_set_offset(backchannel_context_t& ctx, const CommandPacketSetOffset& packet) override;
    virtual bool packet_control(backchannel_context_t& ctx, const CommandPacketControl& packet) override;
    virtual bool packet_set_pid(backchannel_context_t& ctx, const CommandPacketSetPid& packet) override;
};
