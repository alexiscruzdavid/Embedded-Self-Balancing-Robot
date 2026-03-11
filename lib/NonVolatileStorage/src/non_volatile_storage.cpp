#include"non_volatile_storage.h"
#include <ahrs.h>
#include <cstring>


/*
Flash KLV keys:

Keys 0x01-0x3F (1-63): the key and the length are stored as 8-bit values and so there is an
overhead of 2 bytes per record stored.

Keys 0x0100-0x1FFF (256-8191): the key is stored as a 16-bit value and the length is stored as a 8-bit value and so there is an
overhead of 3 bytes per record stored.

Keys 0x2000-0x3FFD (8192-16361): the key and the length are stored as 16-bit values and so there is an
overhead of 4 bytes per record stored.

Other keys are invalid and may not be used. In particular keys of 0, 64-255, and > 16361 are invalid.

This gives a total of 16,169 usable keys.
*/

//static constexpr uint16_t PID_ProfileIndexKey = 0x0001;
//static constexpr uint16_t RateProfileIndexKey = 0x0002;
static constexpr uint16_t ACC_CALIBRATION_STATE_KEY = 0x0003;
static constexpr uint16_t GYRO_CALIBRATION_STATE_KEY = 0x0004;
static constexpr uint16_t BALANCE_ANGLE_KEY = 0x0005;

static constexpr uint16_t ACC_OFFSET_KEY = 0x0007;
static constexpr uint16_t GYRO_OFFSET_KEY = 0x0008;
static constexpr uint16_t MAC_ADDRESS_KEY = 0x0008;

static constexpr uint16_t MOTOR_PAIR_PITCH_BALANCE_ANGLE_CONFIG_KEY = 0x0009;
static constexpr uint16_t MOTOR_PAIR_CONTROLLER_FILTERS_CONFIG_KEY = 0x000A;

static constexpr uint16_t FAILSAFE_CONFIG_KEY = 0x000B;

static const std::array<uint16_t, MotorPairController::PID_COUNT> PID_KEYS = {
    0x0100, 0x0101, 0x0102, 0x0103, 0x0104, 0x0105
};

#if defined(USE_ARDUINO_ESP32_PREFERENCES)
static const char* nonVolatileStorageNamespace {"SBRB"}; // Self Balancing RoBot
#endif


/*!
NOTE: NonVolatileStorage load functions return items by value. c++ uses Return Value Optimization (RVO)
so this is not inefficient.
*/
NonVolatileStorage::NonVolatileStorage(uint32_t flashMemorySize)
#if defined(USE_FLASH_KLV)
    : _flashKLV(flashMemorySize)
#endif
{
    (void)flashMemorySize;
}

NonVolatileStorage::NonVolatileStorage() :
    NonVolatileStorage(4096)
{
}

void NonVolatileStorage::init()
{
#if defined(USE_FLASH_KLV)
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    if (_preferences.begin(nonVolatileStorageNamespace, READ_WRITE)) {
        if (!_preferences.getBool("init")) {
            _preferences.putBool("init", true);
        }
        _preferences.end();
    }
#endif
}

int32_t NonVolatileStorage::clear()
{
#if defined(USE_FLASH_KLV)
    return OK;
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    if (_preferences.begin(nonVolatileStorageNamespace, READ_WRITE)) {
        _preferences.clear();
        _preferences.end();
        return OK;
    }
    return ERROR_NOT_WRITTEN;
#else
    return OK;
#endif
}

void NonVolatileStorage::toHexChars(char* charPtr, uint16_t value)
{
    // NOLINTBEGIN(cppcoreguidelines-pro-bounds-pointer-arithmetic,hicpp-signed-bitwise)
    *charPtr++ = '0';
    *charPtr++ = 'x';

    auto digit = static_cast<uint8_t>(value >> 12U);
    *charPtr++ = static_cast<char>((digit <= 9) ? digit +'0' : digit + 'A' - 10);
    digit = static_cast<uint8_t>((value >> 8U) & 0x000FU);
    *charPtr++ = static_cast<char>((digit <= 9) ? digit +'0' : digit + 'A' - 10);
    digit = static_cast<uint8_t>((value >> 4U) & 0x000FU);
    *charPtr++ = static_cast<char>((digit <= 9) ? digit +'0' : digit + 'A' - 10);
    digit = static_cast<uint8_t>(value & 0x000FU);
    *charPtr++ = static_cast<char>((digit <= 9) ? digit +'0' : digit + 'A' - 10);
    *charPtr = 0;
    // NOLINTEND(cppcoreguidelines-pro-bounds-pointer-arithmetic,hicpp-signed-bitwise)
}

int32_t NonVolatileStorage::remove(uint16_t key)
{
#if defined(USE_FLASH_KLV)
    return _flashKLV.remove(key);
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    if (_preferences.begin(nonVolatileStorageNamespace, READ_WRITE)) {
        std::array<char, 8> keyS;
        toHexChars(&keyS[0], key);
        _preferences.remove(&keyS[0]);
        _preferences.end();
    }
    return OK;
#else
    (void)key;
    return OK;
#endif
}


bool NonVolatileStorage::load_item(uint16_t key, void* item, size_t length) const
{
#if defined(USE_FLASH_KLV)
    if (FlashKLV::OK == _flashKLV.read(item, length, key)) {
        return true;
    }
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    if (_preferences.begin(nonVolatileStorageNamespace, READ_ONLY)) {
        std::array<char, 8> keyS;
        toHexChars(&keyS[0], key);
        if (_preferences.isKey(&keyS[0])) {
            _preferences.getBytes(&keyS[0], item, length);
            _preferences.end();
            return true;
        }
        _preferences.end();
    }
#else
    (void)key;
    (void)item;
    (void)length;
#endif
    return false;
}

bool NonVolatileStorage::load_item(uint16_t key, uint8_t pid_profile_index, void* item, size_t length) const
{
    if (pid_profile_index >= PID_PROFILE_COUNT) { 
        return false;
    }
    return load_item(key + pid_profile_index, item, length);
}

int32_t NonVolatileStorage::store_item(uint16_t key, const void* item, size_t length, const void* defaults)
{
#if defined(USE_FLASH_KLV)
    if (!memcmp(defaults, item, length)) {
        // value is the same as default, so no need to store it
        _flashKLV.remove(key);
        return OK_IS_DEFAULT;
    }
    return _flashKLV.write(key, length, item);
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    if (_preferences.begin(nonVolatileStorageNamespace, READ_WRITE)) {
        std::array<char, 8> keyS;
        toHexChars(&keyS[0], key);
        if (!memcmp(defaults, item, length)) {
            // value is the same as default, so no need to store it
            _preferences.remove(&keyS[0]);
            _preferences.end();
            return OK_IS_DEFAULT;
        }
        _preferences.putBytes(&keyS[0], item, length);
        _preferences.end();
        return OK;
    }
    return ERROR_NOT_WRITTEN;
#else
    (void)key;
    (void)item;
    (void)length;
    (void)defaults;
    return ERROR_NOT_WRITTEN;
#endif
}

int32_t NonVolatileStorage::store_item(uint16_t key, uint8_t pid_profile_index, const void* item, size_t length, const void* defaults)
{
    if (pid_profile_index >= PID_PROFILE_COUNT) {
        return ERROR_INVALID_PROFILE;
    }
    return store_item(key + pid_profile_index, item, length, defaults);
}


NonVolatileStorage::calibration_state_e NonVolatileStorage::load_acc_calibration_state() const
{
    calibration_state_e calibrationState {};
    if (load_item(ACC_CALIBRATION_STATE_KEY, &calibrationState, sizeof(calibrationState))) { // cppcheck-suppress knownConditionTrueFalse
        return calibrationState;
    }
    return NOT_CALIBRATED;
}

int32_t NonVolatileStorage::store_acc_calibration_state(calibration_state_e calibrationState)
{
    const calibration_state_e defaultCalibrationState = NOT_CALIBRATED;
    return store_item(ACC_CALIBRATION_STATE_KEY, &calibrationState, sizeof(calibrationState), &defaultCalibrationState);
}

xyz_t NonVolatileStorage::load_acc_offset() const
{
    {xyz_t offset {};
    if (load_item(ACC_OFFSET_KEY, &offset, sizeof(offset))) { // cppcheck-suppress knownConditionTrueFalse
        return offset;
    }}
    return xyz_t { .x = 0.0F, .y = 0.0F, .z = 0.0F };
}

int32_t NonVolatileStorage::store_acc_offset(const xyz_t& offset)
{
    const xyz_t default_offset = { .x = 0.0F, .y = 0.0F, .z = 0.0F };
    return store_item(ACC_OFFSET_KEY, &offset, sizeof(offset), &default_offset);
}

NonVolatileStorage::calibration_state_e NonVolatileStorage::load_gyro_calibration_state() const
{
    calibration_state_e calibrationState {};
    if (load_item(GYRO_CALIBRATION_STATE_KEY, &calibrationState, sizeof(calibrationState))) { // cppcheck-suppress knownConditionTrueFalse
        return calibrationState;
    }
    return NOT_CALIBRATED;
}

int32_t NonVolatileStorage::store_gyro_calibration_state(calibration_state_e calibrationState)
{
    const calibration_state_e defaultCalibrationState = NOT_CALIBRATED;
    return store_item(GYRO_CALIBRATION_STATE_KEY, &calibrationState, sizeof(calibrationState), &defaultCalibrationState);
}

xyz_t NonVolatileStorage::load_gyro_offset() const
{
    {xyz_t offset {};
    if (load_item(GYRO_OFFSET_KEY, &offset, sizeof(offset))) { // cppcheck-suppress knownConditionTrueFalse
        return offset;
    }}
    return xyz_t { .x = 0.0F, .y = 0.0F, .z = 0.0F };
}

int32_t NonVolatileStorage::store_gyro_offset(const xyz_t& offset)
{
    const xyz_t default_offset = { .x = 0.0F, .y = 0.0F, .z = 0.0F };
    return store_item(GYRO_OFFSET_KEY, &offset, sizeof(offset), &default_offset);
}

float NonVolatileStorage::load_balance_angle() const
{
    float balanceAngle {}; // NOLINT(misc-const-correctness)
    if (load_item(BALANCE_ANGLE_KEY, &balanceAngle, sizeof(balanceAngle))) { // cppcheck-suppress knownConditionTrueFalse
        return balanceAngle;
    }
    return DEFAULTS::balanceAngle;
}

int32_t NonVolatileStorage::store_balance_angle(float balanceAngle)
{
    const float default_balance_angle = DEFAULTS::balanceAngle;
    return store_item(BALANCE_ANGLE_KEY, &balanceAngle, sizeof(balanceAngle), &default_balance_angle);
}

failsafe_config_t NonVolatileStorage::load_failsafe_config() // NOLINT(readability-make-member-function-const)
{
    failsafe_config_t config {}; // NOLINT(misc-const-correctness)
    if (load_item(FAILSAFE_CONFIG_KEY, &config, sizeof(config))) { // cppcheck-suppress knownConditionTrueFalse
    }
    return DEFAULTS::FAILSAFE_CONFIG;
}

int32_t NonVolatileStorage::store_failsafe_config(const failsafe_config_t& config)
{
    return store_item(FAILSAFE_CONFIG_KEY, &config, sizeof(config), &DEFAULTS::FAILSAFE_CONFIG);
}

VehicleControllerBase::PIDF_uint16_t NonVolatileStorage::load_pid(uint8_t pid_index) const
{
    assert(pid_index <= MotorPairController::PID_COUNT);
    {VehicleControllerBase::PIDF_uint16_t pid {};
    if (load_item(PID_KEYS[pid_index], &pid, sizeof(pid))) { // cppcheck-suppress knownConditionTrueFalse
        return pid;
    }}
    return DEFAULTS::MOTOR_PAIR_CONTROLLER_PIDS[pid_index];
}

int32_t NonVolatileStorage::store_pid(const VehicleControllerBase::PIDF_uint16_t& pid, uint8_t pid_index)
{
    assert(pid_index <= MotorPairController::PID_COUNT);
    return store_item(PID_KEYS[pid_index], &pid, sizeof(pid), &DEFAULTS::MOTOR_PAIR_CONTROLLER_PIDS[pid_index]);
}

void NonVolatileStorage::reset_pid(uint8_t pid_index)
{
    assert(pid_index <= MotorPairController::PID_COUNT);
    remove(PID_KEYS[pid_index]);
}

void NonVolatileStorage::load_mac_address(uint8_t* mac_address) const // NOLINT(readability-non-const-parameter)
{
#if defined(USE_FLASH_KLV)
    (void)mac_address;
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    if (_preferences.begin(nonVolatileStorageNamespace, READ_ONLY)) {
        std::array<char, 8> keyS;
        toHexChars(&keyS[0], MAC_ADDRESS_KEY);
        _preferences.getBytes(&keyS[0], mac_address, MAC_ADDRESS_LEN);
        _preferences.end();
    }
#else
    (void)mac_address;
#endif
}

int32_t NonVolatileStorage::store_mac_address(const uint8_t* mac_address)
{
#if defined(USE_FLASH_KLV)
    (void)mac_address;
    return OK;
#elif defined(USE_ARDUINO_ESP32_PREFERENCES)
    if (_preferences.begin(nonVolatileStorageNamespace, READ_WRITE)) {
        std::array<char, 8> keyS;
        toHexChars(&keyS[0], MAC_ADDRESS_KEY);
        _preferences.putBytes(&keyS[0], mac_address, MAC_ADDRESS_LEN);
        _preferences.end();
        return OK;
    }
    return ERROR_NOT_WRITTEN;
#else
    (void)mac_address;
    return OK;
#endif
}
