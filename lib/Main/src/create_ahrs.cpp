#include "main.h"

#include <ahrs.h>
#include <imu_bmi270.h>
#include <imu_bno085.h>
#include <imu_filters.h>
#include <imu_lsm6ds3tr_C.h>
#include <imu_m5_stack.h>
#include <imu_m5_unified.h>
#include <imu_mpu6886.h>
#include <imu_null.h>

#if defined(USE_IMU_MPU6886) && !defined(LIBRARY_SENSORS_IMU_USE_SPI_BUS)
#if defined(M5_STACK)
#include <M5Stack.h>
#elif defined(M5_UNIFIED)
#include <M5Unified.h>
#endif
#endif

#include <sensor_fusion.h>


// NOLINTBEGIN(misc-const-correctness)
ImuBase& Main::create_imu(void* i2c_mutex)
{
    // Statically allocate the IMU according the the build flags
#if defined(LIBRARY_SENSORS_IMU_USE_SPI_BUS)

    enum { SPI_FREQUENCY_20_MHZ = 20000000 };
    const BusSpi::spi_pins_t pins = BusSpi::IMU_SPI_PINS;
#if defined(USE_IMU_MPU6886)
    static ImuMpu6886 imuSensor(IMU_AXIS_ORDER, SPI_FREQUENCY_20_MHZ, BusSpi::IMU_SPI_INDEX, pins);
#elif defined(USE_IMU_BMI270)
    static ImuBmi270 imuSensor(IMU_AXIS_ORDER, SPI_FREQUENCY_20_MHZ, BusSpi::IMU_SPI_INDEX, pins);
#elif defined(USE_IMU_BNO085)
    static ImuBno085 imuSensor(IMU_AXIS_ORDER, SPI_FREQUENCY_20_MHZ, IMU_SPI_CS_PIN);
#elif defined(USE_IMU_LSM6DS3TR_C) || defined(USE_IMU_ISM330DHCX) || defined(USE_LSM6DSOX)
    static ImuLsmds63trC imuSensor(IMU_AXIS_ORDER, SPI_FREQUENCY_20_MHZ, BusSpi::IMU_SPI_INDEX, pins);
#endif

#else

#if defined(USE_IMU_MPU6886)
#if defined(M5_STACK)
    const BusI2c::i2c_pins_t pins = IMU_I2C_PINS;
    static IMU_MPU6886 imuSensor(IMU_AXIS_ORDER, pins);
#else
    const BusI2c::i2c_pins_t pins = BusI2c::i2c_pins_t {
        .sda=static_cast<uint8_t>(M5.In_I2C.getSDA()),
        .scl=static_cast<uint8_t>(M5.In_I2C.getSCL()),
        .irq=BusI2c::IRQ_NOT_SET
    };
    static ImuMpu6886 imuSensor(IMU_AXIS_ORDER, pins);
#endif
#elif defined(USE_IMU_BMI270)
    const BusI2c::i2c_pins_t pins = IMU_I2C_PINS;
    static ImuBmi270 imuSensor(IMU_AXIS_ORDER, pins);
#elif defined(USE_IMU_BNO085)
    const BusI2c::i2c_pins_t pins = IMU_I2C_PINS;
    static ImuBno085 imuSensor(IMU_AXIS_ORDER, pins);
#elif defined(USE_IMU_LSM6DS3TR_C) || defined(USE_IMU_ISM330DHCX) || defined(USE_LSM6DSOX)
    const BusI2c::i2c_pins_t pins = IMU_I2C_PINS;
    static ImuLsmds63trC imuSensor(IMU_AXIS_ORDER, pins);
#elif defined(USE_IMU_M5_STACK)
    static ImuM5Stack imuSensor(IMU_AXIS_ORDER);
#elif defined(USE_IMU_M5_UNIFIED)
    static ImuM5Unified imuSensor(IMU_AXIS_ORDER);
#elif defined(FRAMEWORK_TEST)
    (void)i2c_mutex;
    static ImuNull imuSensor;
#else
    static_assert(false && "IMU type not specified");
#endif

#endif

#if !defined(FRAMEWORK_TEST)
    //static_cast<imu_Base&>(imuSensor).init(1000000 / AHRS_TASK_INTERVAL_MICROSECONDS, i2c_mutex);
    static_cast<ImuBase&>(imuSensor).init(i2c_mutex);
#endif

    return imuSensor;
}

Ahrs& Main::create_ahrs(ImuBase& imuSensor, float ahrs_task_interval_seconds)
{
    (void)ahrs_task_interval_seconds;

    // Statically allocate the Sensor Fusion Filter
    // Timings are for 240MHz ESP32-S3
#if defined(USE_COMPLEMENTARY_FILTER)
    // approx 130 microseconds per update
    static ComplementaryFilter sensorFusionFilter;
#elif defined(USE_MAHONY_FILTER)
    // approx 10 microseconds per update
    static MahonyFilter sensorFusionFilter;
#elif defined(USE_VQF)
    static VQF sensorFusionFilter(ahrs_task_interval_seconds, ahrs_task_interval_seconds, ahrs_task_interval_seconds, true, false, false);
#elif defined(USE_VQF_BASIC)
    static BasicVQF sensorFusionFilter(static_cast<float>(ahrs_task_interval_seconds);
#else
    // approx 16 microseconds per update
    static MadgwickFilter sensorFusionFilter;
#endif

#if defined(AHRS_TASK_IS_TIMER_DRIVEN)
    static Ahrs ahrs(Ahrs::TIMER_DRIVEN, sensorFusionFilter, imuSensor);
#else
    static AHRS ahrs(AHRS::INTERRUPT_DRIVEN);
#endif

    return ahrs;
}

// NOLINTEND(misc-const-correctness)
