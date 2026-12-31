// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 dgldgl

#include "fss_imu_driver.hpp"

#include <linux/can.h>

#include <stdexcept>

namespace {
constexpr float kDegreesToRadians = 0.01745329252F;
constexpr float kGravity = 9.80665F;
constexpr int kDefaultBaudrate = 921600;

/** @brief The datasheet node ID (0x7F) is used when none is configured. */
uint16_t node_id_of(uint16_t imu_id) {
  return imu_id ? imu_id : static_cast<uint16_t>(FSS_CANFD_DEFAULT_NODE_ID);
}

}  // namespace

FssIMUDriver::FssIMUDriver(uint16_t imu_id, const std::string& interface_type,
                           const std::string& interface, int baudrate)
    : interface_type_(interface_type), interface_(interface) {
  imu_id_ = imu_id;
  baudrate_ = (baudrate == 0) ? kDefaultBaudrate : baudrate;
  if (interface_type_ == "serial") {
    open_serial();
  } else if (interface_type_ == "can") {
    open_can();
  } else if (interface_type_ == "canfd") {
    open_canfd();
  } else {
    throw std::runtime_error(
        "FSS driver only supports serial, can and canfd interfaces");
  }
}

FssIMUDriver::~FssIMUDriver() { close_transport(); }

void FssIMUDriver::open_serial() {
  serial_ = IMUSerialPort::open(interface_, baudrate_);
  serial_->set_serial_callback(
      std::bind(&FssIMUDriver::serial_rx_cbk, this,
                std::placeholders::_1, std::placeholders::_2));
}

void FssIMUDriver::open_can() {
  can_ = IMUSocketCAN::get_instance(interface_);
  CanCbkFunc callback =
      std::bind(&FssIMUDriver::can_rx_cbk, this, std::placeholders::_1);
  /* AHRS series units configured for CAN forwarding split the UART stream
   * over this ID. */
  can_->add_can_callback(callback,
                         static_cast<uint16_t>(FSS_CAN_UART_PASSTHROUGH_ID));
  /* IMU16460-QY CAN2.0 output.  Node_ID is a signed 16-bit value. */
  for (uint32_t offset = 0; offset < FSS_CAN2_ID_COUNT; ++offset) {
    const int32_t id = can2_base() + static_cast<int32_t>(offset);
    if (id >= 0 && id <= 0x7FF) {
      can_->add_can_callback(callback, static_cast<CanCbkId>(id));
    }
  }
}

int32_t FssIMUDriver::can2_base() const {
  return static_cast<int32_t>(FSS_CAN2_ID_BASE) +
         static_cast<int32_t>(static_cast<int16_t>(imu_id_));
}

void FssIMUDriver::open_canfd() {
  canfd_ = IMUSocketCANFD::open(
      interface_, std::bind(&FssIMUDriver::canfd_rx_cbk, this,
                            std::placeholders::_1));
}

void FssIMUDriver::close_transport() {
  if (serial_) {
    serial_->close();
    return;
  }
  if (can_) {
    can_->remove_can_callback(
        static_cast<uint16_t>(FSS_CAN_UART_PASSTHROUGH_ID));
    for (uint32_t offset = 0; offset < FSS_CAN2_ID_COUNT; ++offset) {
      const int32_t id = can2_base() + static_cast<int32_t>(offset);
      if (id >= 0 && id <= 0x7FF) {
        can_->remove_can_callback(static_cast<CanCbkId>(id));
      }
    }
    return;
  }
  if (canfd_) canfd_->close();
}

void FssIMUDriver::serial_rx_cbk(const uint8_t* data, size_t length) {
  for (size_t index = 0; index < length; ++index) {
    if (fss_uart_input(&raw_, data[index]) == 1) {
      apply_uart_frame(raw_.frame_id, raw_.payload, raw_.payload_len);
    }
  }
}

void FssIMUDriver::can_rx_cbk(const can_frame& frame) {
  if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0) {
    return;
  }

  if (frame.can_id == FSS_CAN_UART_PASSTHROUGH_ID) {
    for (uint8_t index = 0; index < frame.can_dlc; ++index) {
      if (fss_uart_input(&raw_, frame.data[index]) == 1) {
        apply_uart_frame(raw_.frame_id, raw_.payload, raw_.payload_len);
      }
    }
    return;
  }

  /* IMU16460-QY CAN2.0 output.  Only the receive thread touches the samples,
   * so the five frames of one cycle accumulate without locking. */
  if (fss_can2_parse(frame.can_id, frame.data, frame.can_dlc,
                     static_cast<uint16_t>(imu_id_), &can2_sample_) == 0) {
    apply_can2_frame(frame.can_id);
    return;
  }
}

void FssIMUDriver::apply_can2_frame(uint32_t can_id) {
  const int32_t offset = static_cast<int32_t>(can_id) - can2_base();
  std::unique_lock<std::shared_mutex> lock(imu_mutex_);
  switch (offset) {
    case 0:
      for (int axis = 0; axis < 3; ++axis) {
        /* The device reports acceleration in g. */
        sensor_data_.acc[axis] = can2_sample_.acc[axis] * kGravity;
      }
      sensor_data_.temperature = can2_sample_.temperature;
      break;
    case 1:
      for (int axis = 0; axis < 3; ++axis) {
        sensor_data_.gyr[axis] = can2_sample_.gyr[axis] * kDegreesToRadians;
      }
      sensor_data_.cycle = can2_sample_.cycle;
      sensor_data_.status = can2_sample_.status;
      break;
    case 2:
      sensor_data_.euler[0] = can2_sample_.roll * kDegreesToRadians;
      sensor_data_.euler[1] = can2_sample_.pitch * kDegreesToRadians;
      sensor_data_.euler[2] = can2_sample_.yaw * kDegreesToRadians;
      break;
    case 4:
      for (int index = 0; index < 4; ++index) {
        sensor_data_.quat[index] = can2_sample_.quat[index];
      }
      break;
    default:
      break;
  }
}

void FssIMUDriver::canfd_rx_cbk(const canfd_frame& frame) {
  if ((frame.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0) return;
  if (frame.len != FSS_CANFD_FRAME_LEN) return;
  if (!fss_canfd_match(frame.can_id, node_id_of(imu_id_))) return;

  if (!fss_canfd_check_crc(frame.data, frame.len)) {
    const uint32_t errors = ++crc_error_count_;
    if (errors == 1U || errors % 500U == 0U) {
      logger_->warn("FSS IMU: CAN FD CRC mismatch, {} frame(s) dropped",
                    errors);
    }
    return;
  }

  fss_canfd_t data{};
  if (fss_canfd_parse(frame.data, frame.len, &data) != 0) return;

  if (!canfd_frame_logged_.exchange(true)) {
    logger_->info("FSS IMU: CAN FD data frame accepted (can_id 0x{:03X})",
                  frame.can_id & CAN_EFF_MASK);
  }

  std::unique_lock<std::shared_mutex> lock(imu_mutex_);
  for (int axis = 0; axis < 3; ++axis) {
    sensor_data_.gyr[axis] = data.gyr[axis] * kDegreesToRadians;
    sensor_data_.acc[axis] = data.acc[axis];
    sensor_data_.euler[axis] = 0.f;
  }
  for (int index = 0; index < 4; ++index) {
    sensor_data_.quat[index] = data.quat[index];
  }
  sensor_data_.temperature = data.temperature;
  sensor_data_.status = data.run_status;
  sensor_data_.cycle = data.cycle;
}

void FssIMUDriver::apply_uart_frame(uint16_t frame_id,
                                    const uint8_t* payload,
                                    uint16_t length) {
  if (frame_id == FSS_UART_ID_AHRS || frame_id == FSS_UART_ID_AHRS_EXT) {
    fss_ahrs_t ahrs{};
    if (fss_parse_ahrs(payload, length, &ahrs) != 0) return;

    float quat[4];
    fss_euler_to_quat(ahrs.roll, ahrs.pitch, ahrs.yaw, quat);

    std::unique_lock<std::shared_mutex> lock(imu_mutex_);
    for (int axis = 0; axis < 3; ++axis) {
      sensor_data_.gyr[axis] = ahrs.gyr[axis] * kDegreesToRadians;
      /* The UART frame reports acceleration in g. */
      sensor_data_.acc[axis] = ahrs.acc[axis] * kGravity;
    }
    sensor_data_.euler[0] = ahrs.roll * kDegreesToRadians;
    sensor_data_.euler[1] = ahrs.pitch * kDegreesToRadians;
    sensor_data_.euler[2] = ahrs.yaw * kDegreesToRadians;
    for (int index = 0; index < 4; ++index) {
      sensor_data_.quat[index] = quat[index];
    }
    sensor_data_.temperature = ahrs.temperature;
    sensor_data_.status = ahrs.status;
  } else if (frame_id == FSS_UART_ID_QUAT) {
    fss_quat_t quat{};
    if (fss_parse_quat(payload, length, &quat) != 0) return;

    std::unique_lock<std::shared_mutex> lock(imu_mutex_);
    for (int axis = 0; axis < 3; ++axis) {
      sensor_data_.gyr[axis] = quat.gyr[axis] * kDegreesToRadians;
      sensor_data_.acc[axis] = quat.acc[axis] * kGravity;
    }
    for (int index = 0; index < 4; ++index) {
      sensor_data_.quat[index] = quat.quat[index];
    }
    sensor_data_.temperature = quat.temperature;
    sensor_data_.status = quat.status;
  }
}

std::vector<float> FssIMUDriver::get_ang_vel() {
  std::shared_lock<std::shared_mutex> lock(imu_mutex_);
  return {sensor_data_.gyr[0], sensor_data_.gyr[1], sensor_data_.gyr[2]};
}

std::vector<float> FssIMUDriver::get_quat() {
  std::shared_lock<std::shared_mutex> lock(imu_mutex_);
  return {sensor_data_.quat[0], sensor_data_.quat[1], sensor_data_.quat[2],
          sensor_data_.quat[3]};
}

std::vector<float> FssIMUDriver::get_lin_acc() {
  std::shared_lock<std::shared_mutex> lock(imu_mutex_);
  return {sensor_data_.acc[0], sensor_data_.acc[1], sensor_data_.acc[2]};
}

float FssIMUDriver::get_temperature() {
  std::shared_lock<std::shared_mutex> lock(imu_mutex_);
  return sensor_data_.temperature;
}

std::vector<float> FssIMUDriver::get_euler() {
  std::shared_lock<std::shared_mutex> lock(imu_mutex_);
  return {sensor_data_.euler[0], sensor_data_.euler[1],
          sensor_data_.euler[2]};
}

uint32_t FssIMUDriver::get_status() {
  std::shared_lock<std::shared_mutex> lock(imu_mutex_);
  return sensor_data_.status;
}

uint8_t FssIMUDriver::get_cycle() {
  std::shared_lock<std::shared_mutex> lock(imu_mutex_);
  return sensor_data_.cycle;
}