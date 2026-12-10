// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 roboparty_imu contributors

/*
 * Forsense (原极) IMU decoder library.
 * Portable C99 decoders for the Forsense wire formats handled by the driver.
 *
 * UART frame (ref: 原极IMU通信协议手册 v1.3 sections 1.1-1.4, cross-checked
 * against the vendor serial_parse.cpp):
 *
 *   0xAA 0x55 | ID u16 LE | Length u16 LE | Payload (Length bytes) |
 *   CRC32 u32 LE
 *
 * The CRC is the reflected CRC-32 (polynomial 0xEDB88320) with an initial
 * value of 1 and no final XOR, computed over every byte of the frame except
 * the CRC itself.  It is NOT the zlib/PNG CRC-32.
 *
 * AHRS payload (ID 0x0002, 44 bytes; 9-axis units append mag[3], 56 bytes):
 *   time_us u32 | pitch f32 | roll f32 | yaw f32 | acc xyz f32 (g) |
 *   gyr xyz f32 (deg/s) | temp f32 (degC)
 * The extended AHRS frame (ID 0x0022, 49 bytes) appends flag u8 and
 * status u32.
 * Quaternion payload (ID 0x0023, 53 bytes):
 *   time_us u32 | quat wxyz f32 | acc xyz f32 (g) | gyr xyz f32 (deg/s) |
 *   temp f32 (degC) | flag u8 | status u32
 *
 * IMU16460-QY CAN FD frame (ref: IMU16460-QY datasheet v1.5 section 5.1):
 *   extended frame, CAN ID = 0x200 + node ID (default 0x7F), 64-byte payload
 *   with gyro (deg/s), accelerometer (m/s^2), temperature (0.01 degC),
 *   quaternion, a run-status byte and a 10-byte flag block.  The last four
 *   bytes carry the same
 *   CRC-32 over the first 60 bytes.
 *
 * AHRS series classic CAN output (ref: the vendor AHRS_CAN_ROS2 ahrs.cpp):
 *   standard frames 0x65-0x69 (fixed, no node offset), two little-endian
 *   floats per frame:
 *   0x65 roll/pitch, 0x66 yaw/gx, 0x67 gy/gz, 0x68 ax/ay, 0x69 az/temp.
 *   The vendor can_imu_ros1 sample instead forwards the UART stream in
 *   8-byte pieces on CAN ID 0xC8.
 */

#ifndef __FSS_DEC_H__
#define __FSS_DEC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>

#define FSS_UART_HDR1              0xAAU
#define FSS_UART_HDR2              0x55U
#define FSS_UART_ID_AHRS           0x0002U
#define FSS_UART_ID_AHRS_EXT       0x0022U
#define FSS_UART_ID_QUAT           0x0023U

#define FSS_AHRS_PAYLOAD_LEN       44U
#define FSS_AHRS_EXT_PAYLOAD_LEN   49U
#define FSS_AHRS_9AXIS_PAYLOAD_LEN 56U
#define FSS_QUAT_PAYLOAD_LEN       53U

#define FSS_UART_HDR_LEN           6U
#define FSS_UART_CRC_LEN           4U
#define FSS_UART_MAX_PAYLOAD       256U

#define FSS_CANFD_FRAME_LEN        64U
#define FSS_CANFD_ID_BASE          0x200U
#define FSS_CANFD_DEFAULT_NODE_ID  0x7FU
#define FSS_CANFD_CRC_OFFSET       60U

/* Run Status bits of the CAN FD frame (datasheet v1.5 section 5.1); a
 * set bit reports a fault, bit 4 and bits 6-7 are reserved. */
#define FSS_RUN_TIME_SYNC         (1U << 0)
#define FSS_RUN_SENSOR_INIT       (1U << 1)
#define FSS_RUN_OVER_TEMP         (1U << 2)
#define FSS_RUN_DATA_ABNORMAL     (1U << 3)
#define FSS_RUN_DATA_FAULT        (1U << 5)

#define FSS_CAN_ID_BASE            0x65U
#define FSS_CAN_ID_LAST            4U
#define FSS_CAN_UART_PASSTHROUGH_ID 0xC8U

/* CAN_EFF_MASK from <linux/can.h>; repeated here to keep this file C99. */
#define FSS_CAN_EFF_MASK           0x1FFFFFFFU

/**
 * @brief Byte-by-byte decoder state for one Forsense UART frame.
 *
 * Zero-initialize before the first byte.  When fss_uart_input() returns 1,
 * frame_id, payload_len and payload hold the received frame.
 */
typedef struct {
    uint8_t payload[FSS_UART_MAX_PAYLOAD];
    uint16_t idx;
    uint16_t frame_id;
    uint16_t payload_len;
    uint32_t crc;
    uint32_t check;
} fss_raw_t;

/** @brief Decoded AHRS / AHRS extended payload, in device units. */
typedef struct {
    uint32_t time_us;
    float pitch;
    float roll;
    float yaw;
    float acc[3];
    float gyr[3];
    float temperature;
    uint32_t status;
} fss_ahrs_t;

/** @brief Decoded quaternion payload, in device units. */
typedef struct {
    uint32_t time_us;
    float quat[4];
    float acc[3];
    float gyr[3];
    float temperature;
    uint32_t status;
} fss_quat_t;

/** @brief Decoded IMU16460-QY CAN FD payload, in device units. */
typedef struct {
    uint8_t cycle;
    uint16_t gps_week;
    uint32_t gps_ms;
    float gyr[3];
    float acc[3];
    float temperature;
    float quat[4];
    uint8_t run_status;
} fss_canfd_t;

/** @brief Fields of the 0x65-0x69 classic CAN group that have been received. */
enum {
    FSS_CAN_VALID_ROLL_PITCH = 1U << 0,
    FSS_CAN_VALID_YAW_GX     = 1U << 1,
    FSS_CAN_VALID_GY_GZ      = 1U << 2,
    FSS_CAN_VALID_AX_AY      = 1U << 3,
    FSS_CAN_VALID_AZ_TEMP    = 1U << 4
};

/** @brief Accumulated classic CAN attitude group, in device units. */
typedef struct {
    float roll;
    float pitch;
    float yaw;
    float gyr[3];
    float acc[3];
    float temperature;
    uint32_t valid;
} fss_can_t;

/**
 * @brief Feed one byte of the Forsense CRC-32.
 *
 * @param[in] crc Running value; start with 1.
 * @param[in] data Bytes to fold in.
 * @param[in] len Number of bytes.
 * @return Updated CRC value.
 */
uint32_t fss_crc32_update(uint32_t crc, const uint8_t *data, size_t len);

/**
 * @brief Forsense CRC-32 (initial value 1, no final XOR) of a buffer.
 *
 * @param[in] data Buffer to check.
 * @param[in] len Number of bytes.
 * @return CRC value.
 */
uint32_t fss_crc32(const uint8_t *data, size_t len);

/**
 * @brief Feed one received byte to the UART frame state machine.
 *
 * @param[in,out] raw Decoder state.
 * @param[in] data Received byte.
 * @return 1 when a frame with a valid CRC is complete, 0 when more bytes are
 *         needed, -1 when a frame was discarded.
 */
int fss_uart_input(fss_raw_t *raw, uint8_t data);

/**
 * @brief Decode an AHRS payload.
 *
 * @param[in] payload Payload of frame 0x0002 or 0x0022.
 * @param[in] len Payload length; 44, 49 or 56 bytes.
 * @param[out] out Decoded fields.  status is 0 unless len is 49.
 * @return 0 on success, -1 on invalid arguments.
 */
int fss_parse_ahrs(const uint8_t *payload, uint16_t len, fss_ahrs_t *out);

/**
 * @brief Decode a quaternion payload (frame 0x0023).
 *
 * @param[in] payload Payload bytes.
 * @param[in] len Payload length; 53 bytes.
 * @param[out] out Decoded fields.
 * @return 0 on success, -1 on invalid arguments.
 */
int fss_parse_quat(const uint8_t *payload, uint16_t len, fss_quat_t *out);

/**
 * @brief Check whether a CAN ID addresses the given IMU16460-QY node.
 *
 * The datasheet specifies 0x200 + node ID.  The bare node ID is accepted as
 * well because some units have been reported to send it without the 0x200
 * offset.
 *
 * @param[in] can_id Raw Linux can_id, flags included.
 * @param[in] node_id Configured node ID of the IMU.
 * @return 1 when the frame belongs to the node, 0 otherwise.
 */
int fss_canfd_match(uint32_t can_id, uint16_t node_id);

/**
 * @brief Verify the CRC-32 at the end of an IMU16460-QY CAN FD frame.
 *
 * @param[in] data Frame payload.
 * @param[in] len Payload length; must be 64.
 * @return 1 when the CRC matches, 0 otherwise.
 */
int fss_canfd_check_crc(const uint8_t *data, uint8_t len);

/**
 * @brief Decode an IMU16460-QY CAN FD frame payload.
 *
 * @param[in] data Frame payload.
 * @param[in] len Payload length; must be 64.
 * @param[out] out Decoded fields.  quat[0] is Q0 (scalar part).
 * @return 0 on success, -1 on invalid arguments.
 * @note The CRC is not verified here; call fss_canfd_check_crc() first.
 */
int fss_canfd_parse(const uint8_t *data, uint8_t len, fss_canfd_t *out);

/**
 * @brief Decode one frame of the classic CAN attitude group.
 *
 * @param[in] can_id Standard 11-bit CAN ID without flags.
 * @param[in] data Frame payload.
 * @param[in] dlc Frame length; must be 8.
 * @param[in,out] out Accumulator; only the fields of this frame change and
 *                  the matching FSS_CAN_VALID_* bit is set.
 * @return 0 on success, -1 when the frame does not belong to the group.
 */
int fss_can_parse(uint32_t can_id, const uint8_t *data, uint8_t dlc,
                  fss_can_t *out);

/**
 * @brief Convert Forsense Euler angles to a quaternion.
 *
 * @param[in] roll Roll angle in degrees.
 * @param[in] pitch Pitch angle in degrees.
 * @param[in] yaw Yaw angle in degrees.
 * @param[out] quat Result as {w, x, y, z}, body X-Y-Z (roll-pitch-yaw)
 *                  rotation.
 */
void fss_euler_to_quat(float roll, float pitch, float yaw, float quat[4]);

#ifdef __cplusplus
}
#endif

#endif /* __FSS_DEC_H__ */
