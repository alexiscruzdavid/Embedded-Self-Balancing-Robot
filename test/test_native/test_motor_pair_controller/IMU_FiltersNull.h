#pragma once

#include <imu_filters_base.h>


/*!
NULL IMU Filters class, useful for test code.
*/
class ImuFiltersNull : public ImuFiltersBase {
public:
    virtual ~ImuFiltersNull() = default;
    ImuFiltersNull() = default;

    // ImuFiltersNull is not copyable or moveable
    ImuFiltersNull(const ImuFiltersNull&) = delete;
    ImuFiltersNull& operator=(const ImuFiltersNull&) = delete;
    ImuFiltersNull(ImuFiltersNull&&) = delete;
    ImuFiltersNull& operator=(ImuFiltersNull&&) = delete;

    void filter(xyz_t& gyro_rps, xyz_t& acc, float deltaT, Debug& debug) override {
        (void)gyro_rps;
        (void)acc;
        (void)deltaT;
        (void)debug;
    }
};
