#include "imu_filters.h"


ImuFilters::ImuFilters(float frequencyCutoff, float deltaT) :
    _deltaT(deltaT),
    _filters { .gyro_lpf1_hz = static_cast<uint16_t>(frequencyCutoff) },
    _gyroLPF(frequencyCutoff, deltaT),
    _accLPF(frequencyCutoff, deltaT)
{
}

ImuFilters::ImuFilters() :
    _deltaT(1.0F),
    _filters { .gyro_lpf1_hz = 0 }
{
    _gyroLPF.set_to_passthrough();
    _accLPF.set_to_passthrough();
}

void ImuFilters::filter(xyz_t& gyro_rps, xyz_t& acc, float deltaT, Debug& debug) // cppcheck-suppress constParameterReference; false positive
{
    (void)deltaT;
    (void)debug;
    gyro_rps = _gyroLPF.filter(gyro_rps);
    acc = _accLPF.filter(acc);
}

void ImuFilters::setFilters(const filters_t& filters, float deltaT)
{
    _filters = filters;
    if (filters.gyro_lpf1_hz == 0) { // NOLINT(bugprone-branch-clone)
        _gyroLPF.set_to_passthrough();
    } else {
        _gyroLPF.set_cutoff_frequency_and_reset(filters.gyro_lpf1_hz, deltaT);
    }
}