# pragma once

#include "motor_pair_controller.h"


size_t pack_telemetry_data_mpc(uint8_t* telemetryDataPtr, uint32_t id, uint32_t sequence_number,
    const MotorPairController& motor_pair_controller); // NOLINT(readability-avoid-const-params-in-decls) false positive
