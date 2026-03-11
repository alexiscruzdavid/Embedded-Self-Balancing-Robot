#include "motors_bala_c.h"
#include "motors_4encoder_motor.h"

#include <unity.h>

void setUp()
{
}

void tearDown()
{
}

void test_motor_construction()
{
    enum {STEPS_PER_REVOLUTION = 123};

    const Motors4EncoderMotor motors(0, 0, STEPS_PER_REVOLUTION);
    TEST_ASSERT_EQUAL(STEPS_PER_REVOLUTION, motors.get_steps_per_revolution());
    TEST_ASSERT_EQUAL_INT32(0, motors.get_left_encoder());
    TEST_ASSERT_EQUAL_INT32(0, motors.get_right_encoder());
}

void test_BalaC_motors_clipping()
{
    constexpr float deadbandPower = 0.0F;
    const MotorsBalaC motors(deadbandPower);

    TEST_ASSERT_EQUAL_UINT32(0, motors.get_steps_per_revolution());
    TEST_ASSERT_EQUAL_FLOAT(0.0F, motors.get_deadband_power());
    TEST_ASSERT_EQUAL_INT32(0, motors.get_left_encoder());
    TEST_ASSERT_EQUAL_INT32(0, motors.get_right_encoder());

    float power = motors.scale_power(0.0F);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, power);
    power = motors.scale_power(0.5F);
    TEST_ASSERT_EQUAL_FLOAT(0.5, power);
    power = motors.scale_power(1.0F);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, power);
    power = motors.scale_power(2.0F);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, power);
    power = motors.scale_power(-0.5F);
    TEST_ASSERT_EQUAL_FLOAT(-0.5F, power);
    power = motors.scale_power(-1.0F);
    TEST_ASSERT_EQUAL_FLOAT(-1.0F, power);
    power = motors.scale_power(-2.0F);
    TEST_ASSERT_EQUAL_FLOAT(-1.0F, power);
}

void test_BalaC_motors_deadband()
{
    constexpr float deadbandPower = 0.2F;
    const MotorsBalaC motors(deadbandPower);

    TEST_ASSERT_EQUAL_FLOAT(deadbandPower, motors.get_deadband_power());

    float power = motors.scale_power(0.0F);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, power);

    power = motors.scale_power(0.01F);
    TEST_ASSERT_EQUAL_FLOAT(0.208F, power);
    power = motors.scale_power(0.1F);
    TEST_ASSERT_EQUAL_FLOAT(0.28F, power);
    power = motors.scale_power(0.2F);
    TEST_ASSERT_EQUAL_FLOAT(0.36F, power);
    power = motors.scale_power(1.0F);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, power);
    power = motors.scale_power(2.0F);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, power);

    power = motors.scale_power(-0.01F);
    TEST_ASSERT_EQUAL_FLOAT(-0.208F, power);
    power = motors.scale_power(-0.1F);
    TEST_ASSERT_EQUAL_FLOAT(-0.28F, power);
    power = motors.scale_power(-0.2F);
    TEST_ASSERT_EQUAL_FLOAT(-0.36F, power);
    power = motors.scale_power(-1.0F);
    TEST_ASSERT_EQUAL_FLOAT(-1.0F, power);
    power = motors.scale_power(-2.0F);
    TEST_ASSERT_EQUAL_FLOAT(-1.0F, power);
}

int main([[maybe_unused]] int argc, [[maybe_unused]] char **argv)
{
    UNITY_BEGIN();

    RUN_TEST(test_motor_construction);
    RUN_TEST(test_BalaC_motors_clipping);
    RUN_TEST(test_BalaC_motors_deadband);

    UNITY_END();
}
