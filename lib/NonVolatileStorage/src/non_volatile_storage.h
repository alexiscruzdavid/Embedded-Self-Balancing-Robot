#pragma once

#include "defaults.h"


#if defined(USE_FLASH_KLV)

#include <FlashKLV.h>

#else

// ESP32 and/or ARDUINO_ARCH_ESP32 are defined by Arduino in platform.txt
#if defined(FRAMEWORK_ARDUINO_ESP32) || defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#if !defined(USE_ARDUINO_ESP32_PREFERENCES)
#define USE_ARDUINO_ESP32_PREFERENCES
#endif
#endif

#if defined(USE_ARDUINO_ESP32_PREFERENCES)
#include <Preferences.h>
#endif

#endif

#include <cstdint>
#include <string>

struct failsafe_config_t;

/*!
*/
class NonVolatileStorage {
public:
    enum {
        OK = 0, OK_IS_DEFAULT,
        ERROR_FLASH_FULL = -1, ERROR_NOT_FOUND = -2, ERROR_NOT_WRITTEN = -3, ERROR_INVALID_PROFILE
    };

    enum { DEFAULT_PID_PROFILE = 0, PID_PROFILE_COUNT = 1 };
    enum { DEFAULT_RATE_PROFILE = 0, RATE_PROFILE_COUNT = 1 };

    enum { READ_WRITE=false, READ_ONLY=true };
    enum { MAC_ADDRESS_LEN = 6 };

    enum calibration_state_e { NOT_CALIBRATED = 0, CALIBRATED = 1 };
public:
    // NOTE: "get" functions are declared const, since they are logically const, although not physically const

    NonVolatileStorage();
    explicit NonVolatileStorage(uint32_t flashMemorySize);
    void init();
    static void toHexChars(char* charPtr, uint16_t value);

    int32_t clear();
    int32_t remove(uint16_t key);

    bool load_item(uint16_t key, void* item, size_t length) const;
    bool load_item(uint16_t key, uint8_t pid_profile_index, void* item, size_t length) const;

    int32_t store_item(uint16_t key, const void* item, size_t length, const void* defaults);
    int32_t store_item(uint16_t key, uint8_t pid_profile_index, const void* item, size_t length, const void* defaults);

    void load_mac_address(uint8_t* mac_address) const;
    int32_t store_mac_address(const uint8_t* mac_address);

    calibration_state_e load_acc_calibration_state() const;
    int32_t store_acc_calibration_state(calibration_state_e calibrationState);

    xyz_t load_acc_offset() const;
    int32_t store_acc_offset(const xyz_t& offset);

    calibration_state_e load_gyro_calibration_state() const;
    int32_t store_gyro_calibration_state(calibration_state_e calibrationState);

    xyz_t load_gyro_offset() const;
    int32_t store_gyro_offset(const xyz_t& offset);


    float load_balance_angle() const;
    int32_t store_balance_angle(float balanceAngle);

    VehicleControllerBase::PIDF_uint16_t load_pid(uint8_t pid_index) const;
    int32_t store_pid(const VehicleControllerBase::PIDF_uint16_t& pid, uint8_t pid_index);
    void reset_pid(uint8_t pid_index);


    failsafe_config_t load_failsafe_config();
    int32_t store_failsafe_config(const failsafe_config_t& config);

private:
#if defined(USE_FLASH_KLV)
    FlashKLV _flashKLV;
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    mutable Preferences _preferences {};
#endif
};
