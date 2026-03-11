#include "imu_filters_null.h"

#include "motor_pair_controller.h"
#include "non_volatile_storage.h"

#include <ahrs.h>
#include <ahrs_message_queue.h>
#include <imu_null.h>
#include <sensor_fusion.h>
#include <sv_telemetry_data.h>

#include <unity.h>

enum { AHRS_TASK_INTERVAL_MICROSECONDS = 5000 };


void setUp()
{
}

void tearDown()
{
}

// NOLINTBEGIN(misc-const-correctness)
void test_motor_pair_controller()
{
    enum { TASK_DENOMINATOR = 2 };
    MotorPairBase& motors = MotorPairController::allocate_motors();
    MotorPairController mpc(AHRS_TASK_INTERVAL_MICROSECONDS, TASK_DENOMINATOR, motors, nullptr);
    TEST_ASSERT_FALSE(mpc.motors_is_on());

    mpc.motors_switch_on();
    TEST_ASSERT_FALSE(mpc.motors_is_on());
    mpc.set_sensor_fusion_filter_is_initializing(false);
    mpc.motors_switch_on();
    TEST_ASSERT_TRUE(mpc.motors_is_on());

    mpc.motors_switch_off();
    TEST_ASSERT_FALSE(mpc.motors_is_on());
    mpc.motors_switch_on();
    TEST_ASSERT_TRUE(mpc.motors_is_on());

    static const std::string pidNameRoll = mpc.get_pid_Name(MotorPairController::ROLL_ANGLE_DEGREES);
    TEST_ASSERT_TRUE(pidNameRoll.compare("ROLL_ANGLE") == 0);

    static const std::string pidNamePitch = mpc.get_pid_Name(MotorPairController::PITCH_ANGLE_DEGREES);
    TEST_ASSERT_TRUE(pidNamePitch.compare("PITCH_ANGLE") == 0);

    static const std::string pidNameYaw = mpc.get_pid_Name(MotorPairController::YAW_RATE_DPS);
    TEST_ASSERT_TRUE(pidNameYaw.compare("YAW_RATE") == 0);

    static const std::string pidNameSpeedSerial = mpc.get_pid_Name(MotorPairController::SPEED_SERIAL_DPS);
    TEST_ASSERT_TRUE(pidNameSpeedSerial.compare("SPEED_SERIAL") == 0);

    static const std::string pidNameSpeedParallel = mpc.get_pid_Name(MotorPairController::SPEED_PARALLEL_DPS);
    TEST_ASSERT_TRUE(pidNameSpeedParallel.compare("SPEED_PARALLEL") == 0);

    static const std::string pidNamePosition = mpc.get_pid_Name(MotorPairController::POSITION_DEGREES);
    TEST_ASSERT_TRUE(pidNamePosition.compare("POSITION") == 0);

    TEST_ASSERT_EQUAL(TD_PID::SELF_BALANCING_ROBOT, VehicleControllerBase::SELF_BALANCING_ROBOT);
    TEST_ASSERT_EQUAL(TD_PID::AIRCRAFT, VehicleControllerBase::AIRCRAFT);

    TEST_ASSERT_TRUE(static_cast<int>(TD_PID::MAX_PID_COUNT) >= static_cast<int>(MotorPairController::PID_COUNT));
}

void test_motor_pair_controller_pid_indexes()
{
    TEST_ASSERT_TRUE(static_cast<int>(MotorPairController::ROLL_ANGLE_DEGREES) == static_cast<int>(TD_SBR_PID::ROLL_ANGLE));
    TEST_ASSERT_TRUE(static_cast<int>(MotorPairController::PITCH_ANGLE_DEGREES) == static_cast<int>(TD_SBR_PID::PITCH_ANGLE));
    TEST_ASSERT_TRUE(static_cast<int>(MotorPairController::YAW_RATE_DPS) == static_cast<int>(TD_SBR_PID::YAW_RATE));
    TEST_ASSERT_TRUE(static_cast<int>(MotorPairController::SPEED_SERIAL_DPS) == static_cast<int>(TD_SBR_PID::SPEED_SERIAL));
    TEST_ASSERT_TRUE(static_cast<int>(MotorPairController::SPEED_PARALLEL_DPS) == static_cast<int>(TD_SBR_PID::SPEED_PARALLEL));
    TEST_ASSERT_TRUE(static_cast<int>(MotorPairController::POSITION_DEGREES) == static_cast<int>(TD_SBR_PID::POSITION));
}

void test_motor_non_volatile_storage()
{
    std::array<char, 8> chars;

    NonVolatileStorage::toHexChars(&chars[0], 0x1234);
    TEST_ASSERT_EQUAL('0', chars[0]);
    TEST_ASSERT_EQUAL('x', chars[1]);
    TEST_ASSERT_EQUAL('1', chars[2]);
    TEST_ASSERT_EQUAL('2', chars[3]);
    TEST_ASSERT_EQUAL('3', chars[4]);
    TEST_ASSERT_EQUAL('4', chars[5]);
    TEST_ASSERT_EQUAL(0, chars[6]);

    NonVolatileStorage::toHexChars(&chars[0], 0x010C);
    TEST_ASSERT_EQUAL('0', chars[0]);
    TEST_ASSERT_EQUAL('x', chars[1]);
    TEST_ASSERT_EQUAL('0', chars[2]);
    TEST_ASSERT_EQUAL('1', chars[3]);
    TEST_ASSERT_EQUAL('0', chars[4]);
    TEST_ASSERT_EQUAL('C', chars[5]);
    TEST_ASSERT_EQUAL(0, chars[6]);
}

int main([[maybe_unused]] int argc, [[maybe_unused]] char **argv)
{
    UNITY_BEGIN();

    RUN_TEST(test_motor_pair_controller);
    RUN_TEST(test_motor_pair_controller_pid_indexes);
    RUN_TEST(test_motor_non_volatile_storage);

    UNITY_END();
}
// NOLINTEND(misc-const-correctness)
