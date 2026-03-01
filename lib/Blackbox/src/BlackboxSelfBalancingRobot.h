#pragma once

#include <blackbox.h>

struct blackbox_context_t;

/*!
Class to write out the Blackbox header, written in writeSystemInformation()
*/
class BlackboxSelfBalancingRobot : public Blackbox {
public:
    BlackboxSelfBalancingRobot(uint32_t pidLooptimeUs, BlackboxCallbacksBase& callbacks, BlackboxSerialDevice& serialDevice) :
        Blackbox(pidLooptimeUs, callbacks, serialDevice)
        {}
public:
    virtual Blackbox::write_e write_system_information(const blackbox_context_t& ctx) override;
};
