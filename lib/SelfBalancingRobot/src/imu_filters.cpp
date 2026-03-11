#include "imu_filters.h"


ImuFilters::ImuFilters(float frequency_cutoff, float delta_t) :
    _delta_t(delta_t),
    _filters { .gyro_lpf1_hz = static_cast<uint16_t>(frequency_cutoff) },
    _gyro_lpf(frequency_cutoff, delta_t),
    _acc_lpf(frequency_cutoff, delta_t)
{
}

ImuFilters::ImuFilters() :
    _delta_t(1.0F),
    _filters { .gyro_lpf1_hz = 0 }
{
    _gyro_lpf.set_to_passthrough();
    _acc_lpf.set_to_passthrough();
}

void ImuFilters::filter(xyz_t& gyro_rps, xyz_t& acc, float delta_t, Debug& debug) // cppcheck-suppress constParameterReference; false positive
{
    (void)delta_t;
    (void)debug;
    gyro_rps = _gyro_lpf.filter(gyro_rps);
    acc = _acc_lpf.filter(acc);
}

void ImuFilters::set_filters(const filters_t& filters, float delta_t)
{
    _filters = filters;
    if (filters.gyro_lpf1_hz == 0) {
        _gyro_lpf.set_to_passthrough();
    } else {
        _gyro_lpf.set_cutoff_frequency_and_reset(filters.gyro_lpf1_hz, delta_t);
    }
}