// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 dgldgl

#pragma once

extern "C" {
#include "fss_dec.h"
}

#include <atomic>
#include <memory>
#include <shared_mutex>
#include <string>
#include <vector>

#include "imu_driver.hpp"
#include "protocol/can/socket_can.hpp"
#include "protocol/canfd/socket_canfd.hpp"
#include "protocol/serial/serial_port.hpp"

/**
 * @brief Forsense IMU driver supporting serial, CAN and CAN FD.
 *
 * Serial and classic CAN carry the Forsense UART frame format; CAN FD
 * carries the IMU16460-QY 64-byte frame.  Classic CAN additionally accepts
 * the IMU16460-QY CAN2.0 active output (0x203 + node ID .. 0x207 + node ID).
 * Every transport fills the same sensor-data cache.  Public getters are
 * thread-safe.
 */
class FssIMUDriver : public IMUDriver {
 public:
  /**
   * @brief Open a Forsense transport and start receiving data.
   * @param[in] imu_id CAN node ID.  0 selects the datasheet default 0x7F on
   *            CAN FD.  For the classic CAN2.0 output it is used literally as
   *            a signed 16-bit Node_ID (0 gives IDs 0x203..0x207; the
   *            document default -385 is 65151 or 0xFE7F).
   * @param[in] interface_type Transport name: `serial`, `can` or `canfd`.
   * @param[in] interface Serial device path or Linux SocketCAN interface.
   * @param[in] baudrate Serial baud rate; 0 selects 921600.  Ignored on CAN.
   * @throws std::runtime_error If the transport is unsupported or cannot open.
   */
  FssIMUDriver(uint16_t imu_id, const std::string& interface_type,
               const std::string& interface, int baudrate = 0);

  /** @brief Stop reception and release transport resources. */
  ~FssIMUDriver() override;

  /** @brief Angular velocity {x, y, z} in rad/s, in the device frame. */
  std::vector<float> get_ang_vel() override;
  /** @brief Attitude quaternion {w, x, y, z}, in the device frame. */
  std::vector<float> get_quat() override;
  /** @brief Linear acceleration {x, y, z} in m/s^2, in the device frame. */
  std::vector<float> get_lin_acc() override;
  /** @brief Device temperature in degrees Celsius. */
  float get_temperature() override;

  /**
   * @brief Euler angles {roll, pitch, yaw} in radians.
   * @note Zero on CAN FD, where the device reports attitude as a quaternion
   *       only.
   */
  std::vector<float> get_euler();
  /**
   * @brief Device status of the last frame.
   * @note AHRS status word on serial and classic CAN, the IMU16460-QY
   *       run-status byte on CAN FD, 0 before the first frame.
   */
  uint32_t get_status();
  /** @brief Cycle counter of the last IMU16460-QY CAN FD frame, else 0. */
  uint8_t get_cycle();

 private:
  void open_serial();
  void open_can();
  void open_canfd();
  void close_transport();
  void serial_rx_cbk(const uint8_t* data, size_t length);
  void can_rx_cbk(const can_frame& frame);
  void canfd_rx_cbk(const canfd_frame& frame);
  /** @brief First CAN ID of the CAN2.0 output: 0x203 + signed node ID. */
  int32_t can2_base() const;
  /** @brief Copy the CAN2.0 frame with this ID from the accumulator into the
   *         sensor-data cache. */
  void apply_can2_frame(uint32_t can_id);
  /** @brief Decode one complete UART frame (also used by the 0xC8 CAN
   *         passthrough) and update the sensor cache. */
  void apply_uart_frame(uint16_t frame_id, const uint8_t* payload,
                        uint16_t length);

  struct SensorData {
    float quat[4]{};
    float gyr[3]{};
    float acc[3]{};
    float euler[3]{};
    float temperature{};
    uint32_t status{};
    uint8_t cycle{};
  };

  int baudrate_{};
  std::string interface_type_;
  std::string interface_;
  mutable std::shared_mutex imu_mutex_;
  std::shared_ptr<IMUSerialPort> serial_;
  std::shared_ptr<IMUSocketCAN> can_;
  std::shared_ptr<IMUSocketCANFD> canfd_;
  fss_raw_t raw_{};
  fss_can2_t can2_sample_{};
  SensorData sensor_data_{};
  std::atomic<uint32_t> crc_error_count_{0};
  std::atomic<bool> canfd_frame_logged_{false};
};