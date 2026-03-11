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
    ImuFilters(float frequency_cutoff, float delta_t);
    ImuFilters();
public:
    virtual void filter(xyz_t& gyro_rps, xyz_t& acc, float delta_t, Debug& debug) override;
    void set_filters(const filters_t& filters, float delta_t);
protected:
    float _delta_t;
    filters_t _filters;
    PowerTransferFilter1T<xyz_t> _gyro_lpf {};
    PowerTransferFilter1T<xyz_t> _acc_lpf {};
};