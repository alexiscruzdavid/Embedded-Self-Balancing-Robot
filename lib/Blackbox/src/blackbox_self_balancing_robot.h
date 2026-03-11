#pragma once

#include <blackbox.h>

struct blackbox_context_t;

/*!
Class to write out the Blackbox header, written in write_system_information()
*/
class BlackboxSelfBalancingRobot : public Blackbox {
public:
    BlackboxSelfBalancingRobot(uint32_t pid_looptime_us, BlackboxCallbacksBase& callbacks, BlackboxSerialDevice& serial_device) :
        Blackbox(pid_looptime_us, callbacks, serial_device)
        {}
public:
    virtual Blackbox::write_e write_system_information(const blackbox_context_t& ctx) override;
};
