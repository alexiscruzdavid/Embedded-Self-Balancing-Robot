#pragma once

#include <filter_templates.h>
#include <imu_filters_base.h>
#include <xyz_type.h>

class Debug;


/*!
Simple set of filters with a LPF on each of the gyro and accelerometer axes.
*/
class ImuFilters : public ImuFiltersBase {
public:
    struct filters_t {
        uint16_t gyro_lpf1_hz;
    };
public:
    ImuFilters(float frequencyCutoff, float deltaT);
    ImuFilters();
public:
    virtual void filter(xyz_t& gyro_rps, xyz_t& acc, float deltaT, Debug& debug) override;
    void setFilters(const filters_t& filters, float deltaT);
protected:
    float _deltaT;
    filters_t _filters;
    PowerTransferFilter1T<xyz_t> _gyroLPF {};
    PowerTransferFilter1T<xyz_t> _accLPF {};
};