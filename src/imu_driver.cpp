// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 Luo1imasi
// Copyright (C) 2026 dgldgl
/**
 * @file imu_driver.cpp
 * @brief Factory implementation for creating IMU driver instances.
 * @details Provides IMUDriver::create_imu() to instantiate the appropriate
 *          driver backend based on configuration (e.g., HiPNUC, MCT7123, FSS).
 */

#include "imu_driver.hpp"

#include "drivers/hipnuc/hipnuc_imu_driver.hpp"
#include "drivers/mct7123/mct7123_imu_driver.hpp"
#include "drivers/fss/fss_imu_driver.hpp"

std::shared_ptr<IMUDriver> IMUDriver::create_imu(uint16_t imu_id, const std::string& interface_type, const std::string& interface,
                                                const std::string& imu_type, const int baudrate) {
    if (imu_type == "HIPNUC") {
        return std::make_shared<HipnucIMUDriver>(imu_id, interface_type, interface, baudrate);
    } else if (imu_type == "MCT7123") {
        return std::make_shared<Mct7123IMUDriver>(imu_id, interface_type, interface, baudrate);
    } else if (imu_type == "FSS") {
        return std::make_shared<FssIMUDriver>(imu_id, interface_type, interface, baudrate);
    } else {
        throw std::runtime_error("IMU type not supported");
    }
}
