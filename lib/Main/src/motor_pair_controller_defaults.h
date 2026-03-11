#pragma once

#include "targets.h"
#include "motor_pair_controller.h"
#include <pid_controller.h>

// MOTORS_BALA_2
const MotorPairController::vehicle_t VEHICLE_BALA2 = {
    .max_motor_rpm                =  200.0F, // this is an estimate of max _rpm under load
    .wheel_diameter_mm            =  45.0F,
    .wheel_track_mm               =  75.0F,
    .pitch_balance_angle_degrees   =  -2.5F,
    .motor_switch_off_angle_degrees =  70.0F,
    .encoder_steps_per_revolution  = 420.0F
};

// MOTORS_BALA_C
const MotorPairController::vehicle_t VEHICLE_BALA_C = {
    .max_motor_rpm                = 80.0F,
    .wheel_diameter_mm            = 66.5F,
    .wheel_track_mm               = 70.0F,
    .pitch_balance_angle_degrees   = 13.0F,
    .motor_switch_off_angle_degrees = 70.0F,
    .encoder_steps_per_revolution  =  0.0F
};

// MOTORS_4_ENCODER_MOTOR
const MotorPairController::vehicle_t VEHICLE_4EncoderMotor = {
    .max_motor_rpm                = 170.0F,
    .wheel_diameter_mm            =  68.0F,
    .wheel_track_mm               = 180.0F,
    .pitch_balance_angle_degrees   =  -0.5F,
    .motor_switch_off_angle_degrees =  65.0F,
    .encoder_steps_per_revolution  = 750.0F
};

// MOTORS_GO_PLUS_2 and MOTORS_ATOMIC_MOTION_BASE
const MotorPairController::vehicle_t VEHICLE_GO_PLUS2 = {
    .max_motor_rpm                 = 100.0F,
    .wheel_diameter_mm             =  56.0F,
    .wheel_track_mm                = 155.0F,
    .pitch_balance_angle_degrees    =   0.0F,
    .motor_switch_off_angle_degrees  =  70.0F,
    .encoder_steps_per_revolution   =   0.0F
};

// OTHER
const MotorPairController::vehicle_t VEHICLE_OTHER = {
    .max_motor_rpm                 =  100.0F,
    .wheel_diameter_mm             =   68.0F,
    .wheel_track_mm                =  170.0F,
    .pitch_balance_angle_degrees    =    0.0F,
    .motor_switch_off_angle_degrees  =   70.0F,
    .encoder_steps_per_revolution   = 1000.0F
};

#if defined(MOTORS_BALA_2)

const MotorPairController::vehicle_t& gVehicle = VEHICLE_BALA2;

#elif defined(MOTORS_BALA_C)

const MotorPairController::vehicle_t& gVehicle = VEHICLE_BALA_C;

#elif defined(MOTORS_4_ENCODER_MOTOR)

const MotorPairController::vehicle_t& gVehicle = VEHICLE_4EncoderMotor;

#elif defined(MOTORS_GO_PLUS_2) || defined(MOTORS_ATOMIC_MOTION_BASE)

const MotorPairController::vehicle_t& gVehicle = VEHICLE_GO_PLUS2;

#elif defined(MOTORS_ROLLER_CAN) || defined(MOTORS_PWR_CAN) || defined(MOTORS_O_DRIVE_CAN) || defined(MOTORS_O_DRIVE_TWAI) || defined(MOTORS_GPIO)

const MotorPairController::vehicle_t& gVehicle = VEHICLE_OTHER;

#endif
