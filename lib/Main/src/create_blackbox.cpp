#include "main.h"

#include <ahrs.h>

#include <blackbox_callbacks.h>
#include <blackbox_self_balancing_robot.h>

#include <ahrs_message_queue.h>
#include <blackbox_serial_device_sdcard.h>
#include <time_microseconds.h>


#if defined(USE_BLACKBOX)
/*!
Statically allocate the Blackbox and associated objects.
*/
Blackbox& Main::create_blackbox(uint32_t task_interval_microseconds)
{
    static BlackboxCallbacks            blackboxCallbacks;
    static BlackboxSerialDeviceSDCard   blackboxSerialDevice(BlackboxSerialDeviceSDCard::SDCARD_SPI_PINS); // NOLINT(misc-const-correctness) false positive

    static BlackboxSelfBalancingRobot   blackbox(task_interval_microseconds, blackboxCallbacks, blackboxSerialDevice);
    //cockpit.setBlackbox(blackbox);
    blackbox.init({
        .sample_rate = Blackbox::RATE_ONE,
        .device = Blackbox::DEVICE_SDCARD,
        //.device = Blackbox::DEVICE_NONE,
        .mode = Blackbox::MODE_NORMAL, // logging starts on arming, file is saved when disarmed
        //.mode = Blackbox::MODE_ALWAYS_ON
    });

    return blackbox;
}
#endif
