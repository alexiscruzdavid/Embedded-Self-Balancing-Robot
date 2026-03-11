#include "backchannel_sbr.h"
#include "blackbox_callbacks.h"
#if defined(M5_STACK) || defined(M5_UNIFIED)
#include "buttons_m5.h"
#endif
#include "cockpit.h"
#include "dashboard.h"
#include "dashboard_task.h"
#include "imu_filters.h"
#include "main.h"
#include "motor_pair_controller.h"
#include "non_volatile_storage.h"
#if defined(M5_STACK) || defined(M5_UNIFIED)
#include "screen_m5.h"
#endif


#if defined(LIBRARY_RECEIVER_USE_ESPNOW)
#include <HardwareSerial.h>
#endif

#if defined(M5_STACK)
#include <M5Stack.h>
#elif defined(M5_UNIFIED)
#include <M5Unified.h>
#endif


#include <ahrs.h>
#include <ahrs_message_queue.h>
#include <ahrs_task.h>
#include <backchannel_task.h>
#if defined(USE_BLACKBOX)
#include <blackbox_task.h>
#endif
#include <cstring>
#include <debug.h>
#if defined(FRAMEWORK_ESPIDF)
#include <esp_timer.h>
#endif
#include <motor_mixer_message_queue.h>
#include <motor_mixer_task.h>
#include <receiver_base.h>
#include <receiver_task.h>
#include <time_microseconds.h>


/*!
Setup for the main loop, motor control task, and AHRS(Attitude and Heading Reference System) task.
*/
void Main::setup()
{
    // Initialize the M5Stack object
#if defined(M5_UNIFIED)
    auto cfg = M5.config(); // NOLINT(readability-static-accessed-through-instance)
    cfg.serial_baudrate = 115200;
    M5.begin(cfg);
    M5.Power.begin();
#if defined(MOTORS_BALA_C)
    // with additional battery, we need to increase charge current
    M5.Power.setChargeCurrent(360);
#endif
#elif defined(M5_STACK)
    //M5Stack::begin(bool LCDEnable, bool SDEnable, bool SerialEnable, bool I2CEnable)
    M5.begin(true, false, false, false);
    M5.IMU.Init();
    M5.Power.begin();
#endif

#if defined(FRAMEWORK_RPI_PICO)
#elif defined(FRAMEWORK_ESPIDF)
    esp_timer_init();
#elif defined(FRAMEWORK_TEST)
#else // defaults to FRAMEWORK_ARDUINO
    Serial.begin(115200);
#endif

    static NonVolatileStorage nvs;
    nvs.init();

    // Create a mutex to ensure there is no conflict between objects using the I2C bus, namely the motors and the AHRS.
    // The mutex is created statically, ie without dynamic memory allocation.
    // If the motors and the AHRS are on separate busses (for example the motors were on a CAN bus, or the AHRS was on an SPI bus),
    // then the mutex is not required and may be set to nullptr.
#if defined(I2C_MUTEX_REQUIRED)
    static StaticSemaphore_t i2c_mutexBuffer;
    SemaphoreHandle_t i2c_mutex = xSemaphoreCreateMutexStatic(&i2c_mutexBuffer);
#else
    void* i2c_mutex = nullptr;
#endif

    ImuBase& imuSensor = create_imu(i2c_mutex); // NOLINT(misc-const-correctness)
    const uint32_t imuSampleRateHz = imuSensor.get_gyro_sample_rate_hz();
    const auto AHRS_task_interval_microseconds = static_cast<uint32_t>(1000000.0F / static_cast<float>(imuSampleRateHz));
    const float ahrs_task_interval_seconds = 1.0F / static_cast<float>(imuSampleRateHz);

    static AhrsMessageQueue ahrs_message_queue; // NOLINT(misc-const-correctness)
    static MotorPairController motor_pair_controller(AHRS_task_interval_microseconds, OUTPUT_TO_MOTORS_DENOMINATOR, MotorPairController::allocate_motors(), i2c_mutex);

    // statically allocate the ImuFilters
    static constexpr float cutoffFrequency = 100.0F;
    static ImuFilters imuFilters(cutoffFrequency, ahrs_task_interval_seconds);
    Ahrs& ahrs = create_ahrs(imuSensor, ahrs_task_interval_seconds);

    ReceiverBase& receiver = create_receiver();
    static Cockpit cockpit; // NOLINT(misc-const-correctness)
    static Debug debug;
    TaskBase::task_info_t task_info {};

#if defined(USE_BLACKBOX)
    Blackbox& blackbox = create_blackbox(motor_pair_controller.get_task_interval_microseconds());
#endif

#if defined(M5_STACK) || defined(M5_UNIFIED)
    // Holding BtnA down while switching on enters calibration mode.
    if (M5.BtnA.isPressed()) {
        calibrateIMUandSave(nvs, imuSensor, ImuBase::CALIBRATE_ACC_AND_GYRO);
    }
    checkIMU_Calibration(nvs, imuSensor);

    // Holding BtnC down while switching on clears the preferences.
    if (M5.BtnC.isPressed()) {
        clear_settings(nvs, motor_pair_controller, ahrs);
    }
    load_settings(nvs, motor_pair_controller);

    // Statically allocate the screen.
    static ScreenM5 screen;
    screen.update_template(receiver); // Update the template as soon as we can, to minimize the time the screen is blank

    // Statically allocate the buttons.
    static ButtonsM5 buttons(&screen);
#if defined(M5_ATOM)
    // The Atom has no BtnB, so it always broadcasts address for binding on startup.
    receiver.broadcast_my_eui();
#else
    // Holding BtnB down while switching on initiates binding.
    if (M5.BtnB.wasPressed()) {
        receiver.broadcast_my_eui();
    }
#endif

    static Dashboard dashboard(&screen, &buttons);
    static dashboard_context_t dashboard_context = {
        .ahrs_message_queue = ahrs_message_queue,
        .motor_pair_controller = motor_pair_controller,
        .receiver = receiver
    };
    _tasks.dashboard_task = DashboardTask::create_task(task_info, dashboard, dashboard_context, DASHBOARD_TASK_PRIORITY, DASHBOARD_TASK_CORE, DASHBOARD_TASK_INTERVAL_MICROSECONDS);
    report_dashboard_task();

#else

    checkIMU_Calibration(nvs, imuSensor);
    load_settings(nvs, motor_pair_controller);
    // no buttons defined, so always broadcast address for binding on startup
    receiver.broadcast_my_eui();

#endif // M5_STACK || M5_UNIFIED

    // Create the tasks
    static MotorMixerMessageQueue motor_mixer_message_queue;

    static ahrs_context_t ahrs_context = {
        .ahrs = ahrs,
        .ahrs_message_queue = ahrs_message_queue,
        .imu_filters = imuFilters,
        .vehicle_controller = motor_pair_controller,
        .motor_mixer_message_queue = motor_mixer_message_queue,
        .debug = debug
    };
    _tasks.ahrs_task = AhrsTask::create_task(task_info, ahrs_context, AHRS_TASK_PRIORITY, AHRS_TASK_CORE, AHRS_task_interval_microseconds);
    print_task_info(task_info);
    //_tasks.vehicleController_task = VehicleControllerTask::create_task(_tasks.vehicleController_taskInfo, motor_pair_controller, MPC_TASK_PRIORITY, MPC_TASK_CORE);

    static motor_mixer_context_t motor_mixer_context = { // NOLINT(misc-const-correctness)
        .motor_mixer_message_queue = motor_mixer_message_queue,
        .rpm_filters = nullptr,
        .debug = debug
    };
    _tasks.motor_mixer_task = MotorMixerTask::create_task(task_info, motor_pair_controller.get_motor_mixer_mutable(), motor_mixer_context, MPC_TASK_PRIORITY, MPC_TASK_CORE);
    print_task_info(task_info);
    static receiver_context_t receiver_context = {
        .motor_pair_controller = motor_pair_controller,
        .receiver = receiver
    };
    _tasks.receiver_task = ReceiverTask::create_task(task_info, receiver, cockpit, receiver_context, RECEIVER_TASK_PRIORITY, RECEIVER_TASK_CORE);
    print_task_info(task_info);
#if defined(USE_BLACKBOX)
    static blackbox_context_t blackbox_context = {
        .ahrs = ahrs,
        .ahrs_message_queue = ahrs_message_queue,
        .motor_pair_controller = motor_pair_controller,
        .imu_filters = imuFilters,
        .cockpit = cockpit,
        .receiver = receiver,
        .debug = debug
    };
    _tasks.blackboxTask = BlackboxTask::create_task(task_info, blackbox, ahrs_message_queue, blackbox_context, BLACKBOX_TASK_PRIORITY, BLACKBOX_TASK_CORE, BLACKBOX_TASK_INTERVAL_MICROSECONDS);
    print_task_info(task_info);
#endif

#if defined(BACKCHANNEL_MAC_ADDRESS) && defined(LIBRARY_RECEIVER_USE_ESPNOW)
    BackchannelBase& backchannel = create_backchannel(receiver);
    static backchannel_context_t backchannel_context = {
        .ahrs = ahrs,
        .ahrs_message_queue = ahrs_message_queue,
        .motor_pair_controller = motor_pair_controller,
        .receiver = receiver,
        .debug = debug,
        .dashboard_task = nullptr,
        .nvs = nvs
    };
    _tasks.backchannel_task = BackchannelTask::create_task(task_info, backchannel, backchannel_context, BACKCHANNEL_TASK_PRIORITY, BACKCHANNEL_TASK_CORE, BACKCHANNEL_TASK_INTERVAL_MICROSECONDS);
    print_task_info(task_info);
#endif
}

void Main::report_dashboard_task()
{
#if defined(USE_ARDUINO_ESP32)
    // The main task is set up by the framework, so just print its details.
    // It has name "loop_task" and priority 1.
    const TaskHandle_t taskHandle = xTaskGetCurrent_taskHandle();
    const UBaseType_t taskPriority = uxTaskPriorityGet(taskHandle);
    const char* taskName = pc_taskGetName(taskHandle);
    Serial.printf("\r\n\r\n**** Main loop task, name:'%s' priority:%u, tickRate:%uHz\r\n", taskName, taskPriority, configTICK_RATE_HZ);
#endif
}

void Main::print_task_info(TaskBase::task_info_t& task_info)
{
#if defined(FRAMEWORK_ARDUINO_ESP32)
    Serial.printf("**** %s, %.*s core:%d, priority:%d, ", task_info.name, 18 - strlen(task_info.name), "                ", static_cast<int>(task_info.core), static_cast<int>(task_info.priority));
    if (task_info.task_interval_microseconds == 0) {
        Serial.printf("interrupt driven\r\n");
    } else {
        if (task_info.task_interval_microseconds / 1000 == 0) {
            Serial.printf("task interval:%4uus\r\n", static_cast<unsigned int>(task_info.task_interval_microseconds));
        } else {
            Serial.printf("task interval:%3ums\r\n", static_cast<unsigned int>(task_info.task_interval_microseconds / 1000));
        }
    }
#else
    std::array<char, 128> buf;
    sprintf(&buf[0], "**** %s, %.*s core:%d, priority:%d, ", task_info.name, static_cast<int>(18 - strlen(task_info.name)), "                ", static_cast<int>(task_info.core), static_cast<int>(task_info.priority));
    printf(&buf[0]);
    if (task_info.task_interval_microseconds == 0) {
        printf("interrupt driven\r\n");
    } else {
        sprintf(&buf[0], "task interval:%ums\r\n", static_cast<unsigned int>(task_info.task_interval_microseconds / 1000));
        printf(&buf[0]);
    }
#endif
}

#if defined(FRAMEWORK_USE_FREERTOS)
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pc_taskName)
{
    assert(false && "stack overflow");
    Serial.printf("\r\n\r\n*********\r\n");
    Serial.printf("********_task '%s' stack overflow ********\r\n", pc_taskName);
    Serial.printf("*********\r\n\r\n");
}
#endif


void Main::checkIMU_Calibration(NonVolatileStorage& non_volatile_storage, ImuBase& imuSensor)
{
    // Set the gyro offsets from non-volatile storage.
#if defined(USE_IMU_M5_UNIFIED)
    // M5_UNIFIED directly uses NVS (non-volatile storage) to store the gyro offsets.
    if (!M5.Imu.loadOffsetFromNVS()) {
        calibrateIMUandSave(non_volatile_storage, imuSensor, ImuBase::CALIBRATE_GYRO_ONLY);
    }
#else
    if (non_volatile_storage.load_gyro_calibration_state() == NonVolatileStorage::CALIBRATED) {
        const xyz_t gyro_offset = non_volatile_storage.load_gyro_offset();
        imuSensor.set_gyro_offset(gyro_offset);
#if !defined(FRAMEWORK_STM32_CUBE) && !defined(FRAMEWORK_TEST)
        std::array<char, 128> buf;
        sprintf(&buf[0], "**** AHRS gyro_offsets loaded from NVS: gx:%f, gy:%f, gz:%f\r\n", static_cast<double>(gyro_offset.x), static_cast<double>(gyro_offset.y), static_cast<double>(gyro_offset.z));
        Serial.print(&buf[0]);
#endif
        if (non_volatile_storage.load_acc_calibration_state() == NonVolatileStorage::CALIBRATED) {
            const xyz_t acc_offset = non_volatile_storage.load_gyro_offset();
            imuSensor.set_acc_offset(acc_offset);
#if !defined(FRAMEWORK_STM32_CUBE) && !defined(FRAMEWORK_TEST)
            sprintf(&buf[0], "**** AHRS acc_offsets loaded from NVS: ax:%f, ay:%f, az:%f\r\n", static_cast<double>(acc_offset.x), static_cast<double>(acc_offset.y), static_cast<double>(acc_offset.z));
            Serial.print(&buf[0]);
#endif
        }
    } else {
        // a calibrate by default only calibrates the gyro, since the SBR may be in an odd orientation when initially switched on
        calibrateIMUandSave(non_volatile_storage, imuSensor, ImuBase::CALIBRATE_GYRO_ONLY);
    }
#endif
}

/*!
Clears the settings stored in nonvolatile storage.
*/
void Main::clear_settings(NonVolatileStorage& non_volatile_storage, MotorPairController& motor_pair_controller, Ahrs& ahrs)
{
#if defined(USE_ARDUINO_ESP32_PREFERENCES)
    non_volatile_storage.clear();
#else
    for (size_t ii = MotorPairController::PID_BEGIN; ii < MotorPairController::PID_COUNT; ++ii) {
        non_volatile_storage.reset_pid(ii);
    }
    non_volatile_storage.store_balance_angle(DEFAULTS::BALANCE_ANGLE);
    non_volatile_storage.store_acc_offset(xyz_t {0.0F, 0.0F, 0.0F});
    non_volatile_storage.store_gyro_offset(xyz_t {0.0F, 0.0F, 0.0F});
#endif
    const xyz_t offset {0, 0, 0};
    ahrs.set_acc_offset(offset);
    ahrs.set_gyro_offset(offset);
    motor_pair_controller.setPitch_balance_angle_degrees(DEFAULTS::BALANCE_ANGLE);
#if defined(FRAMEWORK_ARDUINO)
    Serial.print("**** NVS clear");
#endif
}

/*!
Loads the PID settings for the MotorPairController. Must be called *after* the MPC is created.
*/
void Main::load_settings(NonVolatileStorage& non_volatile_storage, MotorPairController& motor_pair_controller)
{
    const float pitch_balance_angle_degrees =non_volatile_storage.load_balance_angle();
    motor_pair_controller.setPitch_balance_angle_degrees(pitch_balance_angle_degrees);
#if defined(FRAMEWORK_ARDUINO)
    Serial.print("**** BALANCE ANGLE loaded from preferences: ");
    Serial.println(pitch_balance_angle_degrees);
#endif

    // Load the PID constants from preferences, and if they are non-zero then use them to set the motor_pair_controller PIDs.
    for (size_t ii = MotorPairController::PID_BEGIN; ii < MotorPairController::PID_COUNT; ++ii) {
        const pid_constants_uint16_t pid = non_volatile_storage.load_pid(ii);
        motor_pair_controller.set_pid_constants(static_cast<MotorPairController::pid_index_e>(ii), pid);
#if defined(FRAMEWORK_ARDUINO)
        std::string pidName = motor_pair_controller.get_pid_Name(static_cast<MotorPairController::pid_index_e>(ii));
        std::array<char, 128> buf;
        sprintf(&buf[0], "**** %15s PID loaded from preferences: P:%4d, I:%4d, D:%4d, S:%4d K:%4d\r\n", pidName.c_str(), static_cast<int>(pid.kp), static_cast<int>(pid.ki), static_cast<int>(pid.kd), static_cast<int>(pid.ks), static_cast<int>(pid.kk));
        Serial.print(&buf[0]);
#endif
    }
}

/*!
The IMU(Inertial Measurement Unit) is read in the AHRS(Attitude and Heading Reference System) task.
The motors are controlled in the MotorPairController task.
The receiver (joystick) values are obtained in the Receiver task.
*/

void Main::checkStackUsage()
{
#if defined(INCLUDE_uxTaskGetStackHighWaterMark) && false
    static uint32_t ahrsStackUsedMax = 0;
    const UBaseType_t ahrsStackUsed =  _tasks.ahrs_taskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.ahrs_taskInfo.taskHandle);
    if (ahrsStackUsed > ahrsStackUsedMax) {
        ahrsStackUsedMax = ahrsStackUsed;
        Serial.printf("AHRS,                stack used:%d\r\n", ahrsStackUsed);
    }

    static uint32_t mpcStackUsedMax = 0;
    const UBaseType_t mpcStackUsed =  _tasks.vehicleController_taskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.vehicleController_taskInfo.taskHandle);
    if (mpcStackUsed > mpcStackUsedMax) {
        mpcStackUsedMax = mpcStackUsed;
        Serial.printf("MotorPairController, stack used:%d\r\n", mpcStackUsed);
    }

    static uint32_t receiverStackUsedMax = 0;
    const UBaseType_t receiverStackUsed =  _tasks.receiver_taskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.receiver_taskInfo.taskHandle);
    if (receiverStackUsed > receiverStackUsedMax) {
        receiverStackUsedMax = receiverStackUsed;
        Serial.printf("Receiver             stack used:%d\r\n", receiverStackUsed);
    }
    static uint32_t backchannelStackUsedMax = 0;
    const UBaseType_t backchannelStackUsed =  _tasks.backchannel_taskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.backchannel_taskInfo.taskHandle);
    if (backchannelStackUsed > backchannelStackUsedMax) {
        backchannelStackUsedMax = backchannelStackUsed;
        Serial.printf("backchannel,     stack used:%d\r\n", backchannelStackUsed);
    }
#endif
}
