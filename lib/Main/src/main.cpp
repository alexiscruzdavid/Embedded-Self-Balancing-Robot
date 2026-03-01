#include "backchannel_sbr.h"
#include "blackbox_callbacks.h"

#if defined(M5_STACK) || defined(M5_UNIFIED)
#include "buttons_m5.h"
#endif
#include "imu_filters.h"
#include "dashboard.h"
#include "dashboard_task.h"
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
#include "cockpit.h"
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
    static StaticSemaphore_t i2cMutexBuffer;
    SemaphoreHandle_t i2cMutex = xSemaphoreCreateMutexStatic(&i2cMutexBuffer);
#else
    void* i2cMutex = nullptr;
#endif

    ImuBase& imuSensor = createIMU(i2cMutex); // NOLINT(misc-const-correctness)
    const uint32_t imuSampleRateHz = imuSensor.get_gyro_sample_rate_hz();
    const auto AHRS_taskIntervalMicroseconds = static_cast<uint32_t>(1000000.0F / static_cast<float>(imuSampleRateHz));
    const float AHRS_taskIntervalSeconds = 1.0F / static_cast<float>(imuSampleRateHz);

    static AhrsMessageQueue ahrsMessageQueue; // NOLINT(misc-const-correctness)
    static MotorPairController motorPairController(AHRS_taskIntervalMicroseconds, OUTPUT_TO_MOTORS_DENOMINATOR, MotorPairController::allocateMotors(), i2cMutex);

    // statically allocate the ImuFilters
    static constexpr float cutoffFrequency = 100.0F;
    static ImuFilters imuFilters(cutoffFrequency, AHRS_taskIntervalSeconds);
    Ahrs& ahrs = createAHRS(imuSensor, AHRS_taskIntervalSeconds);

    ReceiverBase& receiver = createReceiver();
    static Cockpit cockpit; // NOLINT(misc-const-correctness)
    static Debug debug;
    TaskBase::task_info_t task_info {};

#if defined(USE_BLACKBOX)
    Blackbox& blackbox = createBlackBox(motorPairController.get_task_interval_microseconds());
#endif

#if defined(M5_STACK) || defined(M5_UNIFIED)
    // Holding BtnA down while switching on enters calibration mode.
    if (M5.BtnA.isPressed()) {
        calibrateIMUandSave(nvs, imuSensor, ImuBase::CALIBRATE_ACC_AND_GYRO);
    }
    checkIMU_Calibration(nvs, imuSensor);

    // Holding BtnC down while switching on clears the preferences.
    if (M5.BtnC.isPressed()) {
        clearSettings(nvs, motorPairController, ahrs);
    }
    loadSettings(nvs, motorPairController);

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
        .ahrs_message_queue = ahrsMessageQueue,
        .motor_pair_controller = motorPairController,
        .receiver = receiver
    };
    _tasks.dashboardTask = DashboardTask::create_task(task_info, dashboard, dashboard_context, DASHBOARD_TASK_PRIORITY, DASHBOARD_TASK_CORE, DASHBOARD_TASK_INTERVAL_MICROSECONDS);
    reportDashboardTask();

#else

    checkIMU_Calibration(nvs, imuSensor);
    loadSettings(nvs, motorPairController);
    // no buttons defined, so always broadcast address for binding on startup
    receiver.broadcast_my_eui();

#endif // M5_STACK || M5_UNIFIED

    // Create the tasks
    static MotorMixerMessageQueue motor_mixer_message_queue;

    static ahrs_context_t ahrs_context = {
        .ahrs = ahrs,
        .ahrs_message_queue = ahrsMessageQueue,
        .imu_filters = imuFilters,
        .vehicle_controller = motorPairController,
        .motor_mixer_message_queue = motor_mixer_message_queue,
        .debug = debug
    };
    _tasks.ahrsTask = AhrsTask::create_task(task_info, ahrs_context, AHRS_TASK_PRIORITY, AHRS_TASK_CORE, AHRS_taskIntervalMicroseconds);
    printTaskInfo(task_info);
    //_tasks.vehicleControllerTask = VehicleControllerTask::createTask(_tasks.vehicleControllerTaskInfo, motorPairController, MPC_TASK_PRIORITY, MPC_TASK_CORE);

    static motor_mixer_context_t motor_mixer_context = { // NOLINT(misc-const-correctness)
        .motor_mixer_message_queue = motor_mixer_message_queue,
        .rpm_filters = nullptr,
        .debug = debug
    };
    _tasks.motorMixerTask = MotorMixerTask::create_task(task_info, motorPairController.getMotorMixerMutable(), motor_mixer_context, MPC_TASK_PRIORITY, MPC_TASK_CORE);
    printTaskInfo(task_info);
    static receiver_context_t receiver_context = {
        .motor_pair_controller = motorPairController,
        .receiver = receiver
    };
    _tasks.receiverTask = ReceiverTask::create_task(task_info, receiver, cockpit, receiver_context, RECEIVER_TASK_PRIORITY, RECEIVER_TASK_CORE);
    printTaskInfo(task_info);
#if defined(USE_BLACKBOX)
    static blackbox_context_t blackbox_context = {
        .ahrs = ahrs,
        .ahrs_message_queue = ahrsMessageQueue,
        .motor_pair_controller = motorPairController,
        .imu_filters = imuFilters,
        .cockpit = cockpit,
        .receiver = receiver,
        .debug = debug
    };
    _tasks.blackboxTask = BlackboxTask::create_task(task_info, blackbox, ahrsMessageQueue, blackbox_context, BLACKBOX_TASK_PRIORITY, BLACKBOX_TASK_CORE, BLACKBOX_TASK_INTERVAL_MICROSECONDS);
    printTaskInfo(task_info);
#endif

#if defined(BACKCHANNEL_MAC_ADDRESS) && defined(LIBRARY_RECEIVER_USE_ESPNOW)
    BackchannelBase& backchannel = createBackchannel(receiver);
    static backchannel_context_t backchannel_context = {
        .ahrs = ahrs,
        .ahrs_message_queue = ahrsMessageQueue,
        .motor_pair_controller = motorPairController,
        .receiver = receiver,
        .debug = debug,
        .nvs = nvs
    };
    _tasks.backchannelTask = BackchannelTask::create_task(task_info, backchannel, backchannel_context, BACKCHANNEL_TASK_PRIORITY, BACKCHANNEL_TASK_CORE, BACKCHANNEL_TASK_INTERVAL_MICROSECONDS);
    printTaskInfo(task_info);
#endif
}

void Main::reportDashboardTask()
{
#if defined(USE_ARDUINO_ESP32)
    // The main task is set up by the framework, so just print its details.
    // It has name "loopTask" and priority 1.
    const TaskHandle_t taskHandle = xTaskGetCurrentTaskHandle();
    const UBaseType_t taskPriority = uxTaskPriorityGet(taskHandle);
    const char* taskName = pcTaskGetName(taskHandle);
    Serial.printf("\r\n\r\n**** Main loop task, name:'%s' priority:%u, tickRate:%uHz\r\n", taskName, taskPriority, configTICK_RATE_HZ);
#endif
}

void Main::printTaskInfo(TaskBase::task_info_t& task_info)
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
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    assert(false && "stack overflow");
    Serial.printf("\r\n\r\n*********\r\n");
    Serial.printf("********Task '%s' stack overflow ********\r\n", pcTaskName);
    Serial.printf("*********\r\n\r\n");
}
#endif


void Main::checkIMU_Calibration(NonVolatileStorage& nonVolatileStorage, ImuBase& imuSensor)
{
    // Set the gyro offsets from non-volatile storage.
#if defined(USE_IMU_M5_UNIFIED)
    // M5_UNIFIED directly uses NVS (non-volatile storage) to store the gyro offsets.
    if (!M5.Imu.loadOffsetFromNVS()) {
        calibrateIMUandSave(nonVolatileStorage, imuSensor, ImuBase::CALIBRATE_GYRO_ONLY);
    }
#else
    if (nonVolatileStorage.loadGyroCalibrationState() == NonVolatileStorage::CALIBRATED) {
        const xyz_t gyroOffset = nonVolatileStorage.load_gyro_offset();
        imuSensor.set_gyro_offset(gyroOffset);
#if !defined(FRAMEWORK_STM32_CUBE) && !defined(FRAMEWORK_TEST)
        std::array<char, 128> buf;
        sprintf(&buf[0], "**** AHRS gyroOffsets loaded from NVS: gx:%f, gy:%f, gz:%f\r\n", static_cast<double>(gyroOffset.x), static_cast<double>(gyroOffset.y), static_cast<double>(gyroOffset.z));
        Serial.print(&buf[0]);
#endif
        if (nonVolatileStorage.loadAccCalibrationState() == NonVolatileStorage::CALIBRATED) {
            const xyz_t accOffset = nonVolatileStorage.load_gyro_offset();
            imuSensor.set_acc_offset(accOffset);
#if !defined(FRAMEWORK_STM32_CUBE) && !defined(FRAMEWORK_TEST)
            sprintf(&buf[0], "**** AHRS accOffsets loaded from NVS: ax:%f, ay:%f, az:%f\r\n", static_cast<double>(accOffset.x), static_cast<double>(accOffset.y), static_cast<double>(accOffset.z));
            Serial.print(&buf[0]);
#endif
        }
    } else {
        // a calibrate by default only calibrates the gyro, since the SBR may be in an odd orientation when initially switched on
        calibrateIMUandSave(nonVolatileStorage, imuSensor, ImuBase::CALIBRATE_GYRO_ONLY);
    }
#endif
}

/*!
Clears the settings stored in nonvolatile storage.
*/
void Main::clearSettings(NonVolatileStorage& nonVolatileStorage, MotorPairController& motorPairController, Ahrs& ahrs)
{
#if defined(USE_ARDUINO_ESP32_PREFERENCES)
    nonVolatileStorage.clear();
#else
    for (size_t ii = MotorPairController::PID_BEGIN; ii < MotorPairController::PID_COUNT; ++ii) {
        nonVolatileStorage.reset_pid(ii);
    }
    nonVolatileStorage.storeBalanceAngle(DEFAULTS::balanceAngle);
    nonVolatileStorage.store_acc_offset(xyz_t {0.0F, 0.0F, 0.0F});
    nonVolatileStorage.store_gyro_offset(xyz_t {0.0F, 0.0F, 0.0F});
#endif
    const xyz_t offset {0, 0, 0};
    ahrs.set_acc_offset(offset);
    ahrs.set_gyro_offset(offset);
    motorPairController.setPitchBalanceAngleDegrees(DEFAULTS::balanceAngle);
#if defined(FRAMEWORK_ARDUINO)
    Serial.print("**** NVS clear");
#endif
}

/*!
Loads the PID settings for the MotorPairController. Must be called *after* the MPC is created.
*/
void Main::loadSettings(NonVolatileStorage& nonVolatileStorage, MotorPairController& motorPairController)
{
    const float pitchBalanceAngleDegrees =nonVolatileStorage.loadBalanceAngle();
    motorPairController.setPitchBalanceAngleDegrees(pitchBalanceAngleDegrees);
#if defined(FRAMEWORK_ARDUINO)
    Serial.print("**** BALANCE ANGLE loaded from preferences: ");
    Serial.println(pitchBalanceAngleDegrees);
#endif

    // Load the PID constants from preferences, and if they are non-zero then use them to set the motorPairController PIDs.
    for (size_t ii = MotorPairController::PID_BEGIN; ii < MotorPairController::PID_COUNT; ++ii) {
        const VehicleControllerBase::PIDF_uint16_t pid = nonVolatileStorage.loadPID(ii);
        motorPairController.set_pid_Constants(static_cast<MotorPairController::pid_index_e>(ii), pid);
#if defined(FRAMEWORK_ARDUINO)
        std::string pidName = motorPairController.get_pid_Name(static_cast<MotorPairController::pid_index_e>(ii));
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
    const UBaseType_t ahrsStackUsed =  _tasks.ahrsTaskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.ahrsTaskInfo.taskHandle);
    if (ahrsStackUsed > ahrsStackUsedMax) {
        ahrsStackUsedMax = ahrsStackUsed;
        Serial.printf("AHRS,                stack used:%d\r\n", ahrsStackUsed);
    }

    static uint32_t mpcStackUsedMax = 0;
    const UBaseType_t mpcStackUsed =  _tasks.vehicleControllerTaskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.vehicleControllerTaskInfo.taskHandle);
    if (mpcStackUsed > mpcStackUsedMax) {
        mpcStackUsedMax = mpcStackUsed;
        Serial.printf("MotorPairController, stack used:%d\r\n", mpcStackUsed);
    }

    static uint32_t receiverStackUsedMax = 0;
    const UBaseType_t receiverStackUsed =  _tasks.receiverTaskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.receiverTaskInfo.taskHandle);
    if (receiverStackUsed > receiverStackUsedMax) {
        receiverStackUsedMax = receiverStackUsed;
        Serial.printf("Receiver             stack used:%d\r\n", receiverStackUsed);
    }
    static uint32_t backchannelStackUsedMax = 0;
    const UBaseType_t backchannelStackUsed =  _tasks.backchannelTaskInfo.stackDepthBytes -  uxTaskGetStackHighWaterMark(_tasks.backchannelTaskInfo.taskHandle);
    if (backchannelStackUsed > backchannelStackUsedMax) {
        backchannelStackUsedMax = backchannelStackUsed;
        Serial.printf("backchannel,     stack used:%d\r\n", backchannelStackUsed);
    }
#endif
}
