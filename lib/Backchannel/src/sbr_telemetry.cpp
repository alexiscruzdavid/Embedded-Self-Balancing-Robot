#include "sbr_telemetry.h"
#include <sv_telemetry_data.h>
#include <task_base.h>


/*!
Packs the MotorPairController telemetry data into a TD_MPC packet. Returns the length of the packet.
*/
size_t pack_telemetry_data_mpc(uint8_t* telemetryDataPtr, uint32_t id, uint32_t sequence_number, const MotorPairController& motor_pair_controller)
{
    TD_MPC* td = reinterpret_cast<TD_MPC*>(telemetryDataPtr); // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast,hicpp-use-auto,modernize-use-auto)

    td->id = id;
    td->type = TD_MPC::TYPE;
    td->len = sizeof(TD_MPC);
    const TaskBase* motor_pair_controller_task = motor_pair_controller.get_task();
    td->task_interval_ticks = static_cast<uint8_t>(motor_pair_controller_task->get_tick_count_delta());
    td->sub_type = 0;
    td->sequence_number = static_cast<uint8_t>(sequence_number);

    td->motors = motor_pair_controller.motors_is_on();
    td->control_mode = static_cast<uint8_t>(motor_pair_controller.get_control_mode());

    td->data = motor_pair_controller.get_telemetry_data();

    return td->len;
};
