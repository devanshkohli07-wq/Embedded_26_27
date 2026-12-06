#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum {
    POD_CAN_BITRATE = 250000,
    POD_CAN_LENGTH = 8,
    POD_CAN_TX = 5,
    POD_CAN_RX = 4,
    S1_SAMPLE = 0x110,
    S2_TEMP = 0x200,
    S2_LIDAR = 0x201,
    S2_ACCEL = 0x203,
    S2_GYRO = 0x204,
    S2_ORIENTATION = 0x205,
    S3_TEMP = 0x300,
    S3_HALL = 0x301,
    S3_STATUS = 0x302,
    S4_TEMP = 0x400,
    S4_PRESSURE = 0x401,
    MASTER_HEARTBEAT = 0x50D,
    MASTER_S1_SAMPLE = 0x510,
    MASTER_ORIENTATION = 0x511,
    MASTER_FAULT_STATUS = 0x512,
    MASTER_GATE_RELAY_STATUS = 0x513,
    TELEMETRY_STOP_REQUEST = 0x601,
    TELEMETRY_GATE_RELAY = 0x602,
};

enum {
    S1_GAP_VALID = 1u << 0,
    S1_TEMP_VALID = 1u << 1,
    S1_SPEED_VALID = 1u << 2,
    S1_GAP_CALIBRATED = 1u << 3,
    S1_GAP_OUT_OF_BAND = 1u << 4,
    S1_OVER_TEMP = 1u << 5,
};

enum {
    FAULT_REMOTE = 1u << 0,
    FAULT_SDC = 1u << 1,
    FAULT_CLEARANCE = 1u << 2,
    FAULT_LIM_HOT = 1u << 3,
    FAULT_RTD_LOSS = 1u << 4,
    FAULT_HALL = 1u << 5,
    FAULT_IMU = 1u << 6,
};

static inline uint16_t pod_read_u16(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8) | data[1];
}

static inline void pod_write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}

static inline uint16_t pod_telemetry_id(uint16_t id)
{
    switch (id) {
    case S1_SAMPLE: return MASTER_S1_SAMPLE;
    case S2_TEMP: return 0x503;
    case S2_LIDAR: return 0x509;
    case S2_ACCEL: return 0x50B;
    case S2_GYRO: return 0x50C;
    case S2_ORIENTATION: return MASTER_ORIENTATION;
    case S3_TEMP: return 0x504;
    case S3_HALL: return 0x505;
    case S3_STATUS: return 0x506;
    case S4_TEMP: return 0x507;
    case S4_PRESSURE: return 0x508;
    default: return 0;
    }
}

static inline bool pod_decode_stop(const uint8_t data[POD_CAN_LENGTH], uint16_t *request)
{
    if (memcmp(data, "EST1", 4) != 0 || data[6] != 0 || data[7] != 0) {
        return false;
    }
    *request = pod_read_u16(data + 4);
    return *request != 0;
}

/* GDR1 followed by a big-endian sequence, state (0/1), and a reserved zero. */
static inline bool pod_decode_gate_relay(const uint8_t data[POD_CAN_LENGTH],
                                         uint16_t *sequence, bool *enable)
{
    if (memcmp(data, "GDR1", 4) != 0 || data[6] > 1 || data[7] != 0) {
        return false;
    }
    *sequence = pod_read_u16(data + 4);
    *enable = data[6] == 1;
    return true;
}
