// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 dgldgl

/* Forsense IMU decoders. */

#include "fss_dec.h"

#include <math.h>
#include <string.h>

#define FSS_PI 3.14159265358979323846

uint32_t fss_crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
        }
    }
    return crc;
}

uint32_t fss_crc32(const uint8_t *data, size_t len)
{
    return fss_crc32_update(1U, data, len);
}

int fss_uart_input(fss_raw_t *raw, uint8_t data)
{
    const uint16_t idx = raw->idx;

    if (idx == 0) {
        raw->crc = 1U;
        raw->payload_len = 0U;
        raw->check = 0U;
        if (data != FSS_UART_HDR1) {
            return 0;
        }
        raw->crc = fss_crc32_update(raw->crc, &data, 1U);
        raw->idx = 1;
        return 0;
    }

    if (idx == 1 && data != FSS_UART_HDR2) {
        /* False sync: the 0xAA was data.  The byte may start a new frame. */
        raw->idx = 0;
        if (data == FSS_UART_HDR1) {
            raw->crc = fss_crc32_update(1U, &data, 1U);
            raw->idx = 1;
        }
        return -1;
    }

    /* Header, ID, length and payload are covered by the CRC; the four CRC
     * bytes are not. */
    if (idx >= FSS_UART_HDR_LEN + raw->payload_len) {
        /* The CRC is transmitted little-endian. */
        raw->check |= (uint32_t)data <<
                       (8U * (idx - (FSS_UART_HDR_LEN + raw->payload_len)));
        raw->idx = idx + 1;
        if (raw->idx != FSS_UART_HDR_LEN + raw->payload_len + FSS_UART_CRC_LEN) {
            return 0;
        }
        const int complete = (raw->check == raw->crc) ? 1 : -1;
        raw->idx = 0;
        return complete;
    }

    raw->crc = fss_crc32_update(raw->crc, &data, 1U);
    raw->idx = idx + 1;

    if (idx == 2) {
        raw->frame_id = data;
    } else if (idx == 3) {
        raw->frame_id |= (uint16_t)((uint16_t)data << 8);
    } else if (idx == 4) {
        raw->payload_len = data;
    } else if (idx == 5) {
        raw->payload_len |= (uint16_t)((uint16_t)data << 8);
        if (raw->payload_len == 0U || raw->payload_len > FSS_UART_MAX_PAYLOAD) {
            raw->idx = 0;
            return -1;
        }
    } else if (idx >= FSS_UART_HDR_LEN) {
        raw->payload[idx - FSS_UART_HDR_LEN] = data;
    }

    return 0;
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static float r4(const uint8_t *p)
{
    float v;
    memcpy(&v, p, 4);
    return v;
}

int fss_parse_ahrs(const uint8_t *payload, uint16_t len, fss_ahrs_t *out)
{
    if (payload == NULL || out == NULL ||
        (len != FSS_AHRS_PAYLOAD_LEN && len != FSS_AHRS_EXT_PAYLOAD_LEN &&
         len != FSS_AHRS_9AXIS_PAYLOAD_LEN)) {
        return -1;
    }

    out->time_us = le32(&payload[0]);
    /* Wire order is pitch, roll, yaw. */
    out->pitch = r4(&payload[4]);
    out->roll = r4(&payload[8]);
    out->yaw = r4(&payload[12]);
    out->acc[0] = r4(&payload[16]);
    out->acc[1] = r4(&payload[20]);
    out->acc[2] = r4(&payload[24]);
    out->gyr[0] = r4(&payload[28]);
    out->gyr[1] = r4(&payload[32]);
    out->gyr[2] = r4(&payload[36]);
    out->temperature = r4(&payload[40]);
    out->status = (len == FSS_AHRS_EXT_PAYLOAD_LEN) ? le32(&payload[45]) : 0U;
    return 0;
}

int fss_parse_quat(const uint8_t *payload, uint16_t len, fss_quat_t *out)
{
    if (payload == NULL || out == NULL || len != FSS_QUAT_PAYLOAD_LEN) {
        return -1;
    }

    out->time_us = le32(&payload[0]);
    out->quat[0] = r4(&payload[4]);
    out->quat[1] = r4(&payload[8]);
    out->quat[2] = r4(&payload[12]);
    out->quat[3] = r4(&payload[16]);
    out->acc[0] = r4(&payload[20]);
    out->acc[1] = r4(&payload[24]);
    out->acc[2] = r4(&payload[28]);
    out->gyr[0] = r4(&payload[32]);
    out->gyr[1] = r4(&payload[36]);
    out->gyr[2] = r4(&payload[40]);
    out->temperature = r4(&payload[44]);
    out->status = le32(&payload[49]);
    return 0;
}

int fss_canfd_match(uint32_t can_id, uint16_t node_id)
{
    const uint32_t id = can_id & FSS_CAN_EFF_MASK;

    return (id == (FSS_CANFD_ID_BASE + node_id) || id == node_id) ? 1 : 0;
}

int fss_canfd_check_crc(const uint8_t *data, uint8_t len)
{
    if (data == NULL || len != FSS_CANFD_FRAME_LEN) {
        return 0;
    }
    return (fss_crc32(data, FSS_CANFD_CRC_OFFSET) ==
            le32(&data[FSS_CANFD_CRC_OFFSET])) ? 1 : 0;
}

int fss_canfd_parse(const uint8_t *data, uint8_t len, fss_canfd_t *out)
{
    if (data == NULL || out == NULL || len != FSS_CANFD_FRAME_LEN) {
        return -1;
    }

    out->cycle = data[0];
    out->gps_week = le16(&data[1]);
    out->gps_ms = le32(&data[3]);
    out->gyr[0] = r4(&data[7]);
    out->gyr[1] = r4(&data[11]);
    out->gyr[2] = r4(&data[15]);
    out->acc[0] = r4(&data[19]);
    out->acc[1] = r4(&data[23]);
    out->acc[2] = r4(&data[27]);
    out->temperature = (float)(int16_t)le16(&data[31]) * 0.01F;
    out->quat[0] = r4(&data[33]);
    out->quat[1] = r4(&data[37]);
    out->quat[2] = r4(&data[41]);
    out->quat[3] = r4(&data[45]);
    out->run_status = data[49];
    return 0;
}

int fss_can2_parse(uint32_t can_id, const uint8_t *data, uint8_t dlc,
                   uint16_t node_id, fss_can2_t *out)
{
    if (data == NULL || out == NULL || dlc != 8U) {
        return -1;
    }

    /* CAN_ID = BASE + (int16_t)Node_ID, so a negative node is legal. */
    const int32_t base = (int32_t)FSS_CAN2_ID_BASE + (int32_t)(int16_t)node_id;
    const int32_t offset = (int32_t)can_id - base;
    if (offset < 0 || offset >= (int32_t)FSS_CAN2_ID_COUNT) {
        return -1;
    }

    switch (offset) {
        case 0: {
            for (int i = 0; i < 3; ++i) {
                out->acc[i] = (float)(int16_t)le16(&data[2 * i]) * 0.001F;
            }
            /* x0.01 degC: the last decimal digit is a status nibble. */
            const int32_t raw = (int16_t)le16(&data[6]);
            const int32_t mag = raw < 0 ? -raw : raw;
            out->temperature = (float)((mag / 10) * (raw < 0 ? -1 : 1)) * 0.1F;
            out->temp_status = (uint8_t)(mag % 10);
            out->valid |= FSS_CAN2_VALID_ACC_TEMP;
            break;
        }
        case 1:
            for (int i = 0; i < 3; ++i) {
                out->gyr[i] = (float)(int16_t)le16(&data[2 * i]) * 0.1F;
            }
            out->cycle = data[6];
            out->status = (uint8_t)(data[7] & 0x3FU);
            out->valid |= FSS_CAN2_VALID_GYRO;
            break;
        case 2:
            out->roll = (float)(int16_t)le16(&data[0]) * 0.01F;
            out->pitch = (float)(int16_t)le16(&data[2]) * 0.01F;
            out->yaw = (float)(int16_t)le16(&data[4]) * 0.01F;
            out->valid |= FSS_CAN2_VALID_RPY;
            break;
        case 3:
            out->gps_week = le16(&data[0]);
            out->gps_ms = le32(&data[2]);
            out->valid |= FSS_CAN2_VALID_TIME;
            break;
        default:
            for (int i = 0; i < 4; ++i) {
                out->quat[i] = (float)(int16_t)le16(&data[2 * i]) / 32767.0F;
            }
            out->valid |= FSS_CAN2_VALID_QUAT;
            break;
    }
    return 0;
}

void fss_euler_to_quat(float roll, float pitch, float yaw, float quat[4])
{
    const double r = (double)roll * FSS_PI / 180.0 / 2.0;
    const double p = (double)pitch * FSS_PI / 180.0 / 2.0;
    const double y = (double)yaw * FSS_PI / 180.0 / 2.0;
    const double cr = cos(r), sr = sin(r);
    const double cp = cos(p), sp = sin(p);
    const double cy = cos(y), sy = sin(y);

    quat[0] = (float)(cr * cp * cy + sr * sp * sy);
    quat[1] = (float)(sr * cp * cy - cr * sp * sy);
    quat[2] = (float)(cr * sp * cy + sr * cp * sy);
    quat[3] = (float)(cr * cp * sy - sr * sp * cy);
}