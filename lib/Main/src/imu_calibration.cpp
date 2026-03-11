#include "main.h"

#include <ahrs.h>
#if defined(M5_STACK)
#include <M5Stack.h>
#elif defined(M5_UNIFIED)
#include <M5Unified.h>
#elif defined(FRAMEWORK_ARDUINO)
#if !defined(FRAMEWORK_ARDUINO_ESP32)
#include <Arduino.h>
#endif
#endif

#include "non_volatile_storage.h"


void Main::calibrateIMUandSave(NonVolatileStorage& non_volatile_storage, ImuBase& imu, uint8_t calibration_type)
{
#if defined(M5_STACK) || defined(M5_UNIFIED)
    if (M5.Lcd.width() > 300) {
        M5.Lcd.setTextSize(2);
    }
    M5.Lcd.setTextColor(TFT_GREEN);
    M5.Lcd.fillScreen(TFT_BLACK);

    M5.Lcd.setCursor(0, 0);
    M5.Lcd.printf("Starting gyro calibration\r\n");
    M5.Lcd.printf("Please keep the robot\r\n");
    M5.Lcd.printf("still for 10 seconds\r\n\r\n");
#endif

#if defined(FRAMEWORK_ARDUINO)
    delay(4000); // delay 4 seconds to allow robot to stabilize after user lets go
#endif

#if defined(USE_IMU_M5_UNIFIED)

    (void)non_volatile_storage;
    (void)imu;
    (void)calibration_type;
    // Strength of the calibration operation;
    // 0: disables calibration.
    // 1 is weakest and 255 is strongest.
    enum { CALIBRATION_STRENGTH = 128 };
    M5.Imu.setCalibration(0, CALIBRATION_STRENGTH, 0); // just calibrate the gyro
    for (auto ii = 0; ii < 10; ++ii) {
        M5.Imu.update();
        delay(1000); // 1000ms=1s
        M5.Imu.setCalibration(0, CALIBRATION_STRENGTH, 0); // just calibrate the gyro
    }
    M5.Imu.setCalibration(0, 0, 0);
    M5.Imu.saveOffsetToNVS();
    M5.Lcd.printf("Finished calibration\r\n");
    //M5.Power.powerOff();
    M5.Power.timerSleep(5); // sleep for 5 seconds and reboot

#else

    enum { CALIBRATION_COUNT = 5000 };
    imu.calibrate(calibration_type, CALIBRATION_COUNT);
    const xyz_t gyro_offset = imu.get_gyro_offset();
    const xyz_t acc_offset = imu.get_acc_offset();
    non_volatile_storage.store_gyro_offset(gyro_offset);
    non_volatile_storage.store_gyro_calibration_state(NonVolatileStorage::CALIBRATED);
    if (calibration_type == ImuBase::CALIBRATE_ACC_AND_GYRO) {
        non_volatile_storage.store_acc_offset(acc_offset);
        non_volatile_storage.store_acc_calibration_state(NonVolatileStorage::CALIBRATED);
    }
#if defined(M5_STACK)
    if (M5.Lcd.width() > 300) {
        M5.Lcd.printf("gyro offsets\r\n");
        M5.Lcd.printf("x:%f y:%f z:%f\r\n\r\n", static_cast<double>(gyro_offset.x), static_cast<double>(gyro_offset.y), static_cast<double>(gyro_offset.z));
        M5.Lcd.printf("acc offsets\r\n");
        M5.Lcd.printf("x:%f y:%f z:%f\r\n\r\n", static_cast<double>(acc_offset.x), static_cast<double>(acc_offset.y), static_cast<double>(acc_offset.z));
        M5.Lcd.printf("Finished calibration\r\n");
    }
#if defined(FRAMEWORK_ARDUINO)
    delay(5000); // delay 5 seconds to allow user to read screen
#endif
    M5.Power.reset();
#endif

#endif
}
