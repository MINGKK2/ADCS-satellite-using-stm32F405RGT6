#ifndef MISSION_INTERFACE_H
#define MISSION_INTERFACE_H

#include "cfe.h"
#include "cfe_msg.h"
#include "cfe_sb.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


/*
 * Scheduler wake-up message IDs.
 *
 * UART_APP_WAKEUP_MID:
 *     10 Hz
 *
 * WIFI_TO_WAKEUP_MID:
 *     1 Hz
 */
#define UART_APP_WAKEUP_MID 0x1801
#define WIFI_TO_WAKEUP_MID  0x1802

/*
 * Application message IDs.
 */
#define STM32_SENSOR_TLM_MID            0x0A10
#define MISSION_CAM_CAPTURE_RESULT_MID  0x0A11
#define MISSION_CAM_CAPTURE_CONTEXT_MID 0x1A12
#define TARGET_ANGLE_CMD_MID            0x1A10
#define CALIB_START_CMD_MID             0x1A11
#define PID_CMD_MID                     0x1A13
#define ZERO_YAW_CMD_MID                0x1A14
#define WORKING_CMD_MID                 0x1A15
#define CHARGING_CMD_MID                0x1A16
#define ESTOP_CMD_MID                   0x1A17
#define ESTOP_CLEAR_CMD_MID             0x1A18
#define CAL_GYRO_CMD_MID                0x1A19
#define CAL_MAG_CMD_MID                 0x1A1A
#define CAL_ACCEL_START_CMD_MID         0x1A1B
#define CAL_ACCEL_CAPTURE_CMD_MID       0x1A1C
#define CAL_ACCEL_CANCEL_CMD_MID        0x1A1D
#define SET_ATTITUDE_CMD_MID            0x1A1E

/*
 * UDP protocol.
 */
#define MISSION_WIFI_MAGIC   0xCAFE
#define MISSION_WIFI_VERSION 1

#define MISSION_WIFI_TYPE_TARGET_ANGLE 1
#define MISSION_WIFI_TYPE_SENSOR_TLM   2
#define MISSION_WIFI_TYPE_CALIB_ROLL   3
#define MISSION_WIFI_TYPE_CALIB_PITCH  4
#define MISSION_WIFI_TYPE_CALIB_YAW    5
#define MISSION_WIFI_TYPE_CAM_CAPTURE  6

/* PID */
#define MISSION_WIFI_TYPE_PID_ON            7
#define MISSION_WIFI_TYPE_PID_OFF           8
#define MISSION_WIFI_TYPE_ZERO_YAW          9
#define MISSION_WIFI_TYPE_WORKING           10
#define MISSION_WIFI_TYPE_CHARGING          11
#define MISSION_WIFI_TYPE_ESTOP             12
#define MISSION_WIFI_TYPE_ESTOP_CLEAR       13
#define MISSION_WIFI_TYPE_CAL_GYRO          14
#define MISSION_WIFI_TYPE_CAL_MAG           15
#define MISSION_WIFI_TYPE_CAL_ACCEL_START   16
#define MISSION_WIFI_TYPE_CAL_ACCEL_CAPTURE 17
#define MISSION_WIFI_TYPE_CAL_ACCEL_CANCEL  18
#define MISSION_WIFI_TYPE_SET_ATTITUDE      19

#define MISSION_WIFI_CI_PORT  5000
#define MISSION_WIFI_TO_PORT  5001
#define MISSION_WIFI_ACK_PORT 5002

#define MISSION_CALIB_AXIS_ROLL  1
#define MISSION_CALIB_AXIS_PITCH 2
#define MISSION_CALIB_AXIS_YAW   3

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    float Roll;
    float Pitch;
    float Yaw;

} Mission_TargetAngleCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;
    uint32_t Sequence;
} Mission_CameraCaptureCmd_t;

/*
 * Thong diep mang Sequence cua lenh chup tu GS
 */
typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;
    uint32_t Sequence;

} Mission_CaptureContextMsg_t;

/*
 * Camera capture result telemetry
 * Success = 1: JPEG saved successfully
 * Success = 0: JPEG capture failed
 */

typedef struct
{
    CFE_MSG_TelemetryHeader_t TelemetryHeader;
    uint32_t Sequence;
    uint8_t Success;
    uint8_t Reserved[3];
} Mission_CaptureResultTlm_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;
    uint8_t Axis;
} Mission_CalibStartCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_CalAccelCaptureCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Enabled;

    uint8_t Roll;
    uint8_t Pitch;
    uint8_t Yaw;

} Mission_PidCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_ZeroYawCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_WorkingCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_ChargingCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_EstopCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_EstopClearCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_CalGyroCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_CalMagCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_CalAccelStartCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    uint8_t Value;

} Mission_CalAccelCancelCmd_t;

typedef struct
{
    CFE_MSG_CommandHeader_t CommandHeader;

    float Roll;
    float Pitch;
    float Yaw;

} Mission_SetAttitudeCmd_t;

typedef struct
{
    CFE_MSG_TelemetryHeader_t TelemetryHeader;

    float Temperature;
    float Pressure;
    float Roll;
    float Pitch;
    float Yaw;
    float Voltage;
    float RelativeAltitude;
    float Latitude;
    float Longitude;
    float RemainingEnergy;

} Mission_SensorTlm_t;

typedef struct
{
    uint16_t Magic;
    uint8_t  Version;
    uint8_t  Type;

    uint32_t Sequence;

    float Roll;
    float Pitch;
    float Yaw;

    float Temperature;
    float Pressure;
    
    float Voltage;
    float RelativeAltitude;

    float Latitude;
    float Longitude;

    float RemainingEnergy;

    uint32_t Checksum;

} Mission_WifiPacket_t;

static inline uint32_t Mission_WifiChecksum(const Mission_WifiPacket_t* packet)
{
    const uint8_t* data;
    uint32_t       sum;
    size_t         i;

    if (packet == NULL)
    {
        return 0;
    }

    data = (const uint8_t*)packet;
    sum  = 0;

    for (i = 0; i < offsetof(Mission_WifiPacket_t, Checksum); ++i)
    {
        sum += data[i];
    }

    return sum;
}

static inline void Mission_WifiPrepare(Mission_WifiPacket_t* packet)
{
    if (packet == NULL)
    {
        return;
    }

    packet->Magic   = MISSION_WIFI_MAGIC;
    packet->Version = MISSION_WIFI_VERSION;

    packet->Checksum = 0;
    packet->Checksum = Mission_WifiChecksum(packet);
}

static inline bool Mission_WifiValidate(const Mission_WifiPacket_t* packet, size_t length)
{
    if (packet == NULL)
    {
        return false;
    }

    if (length != sizeof(Mission_WifiPacket_t))
    {
        return false;
    }

    if (packet->Magic != MISSION_WIFI_MAGIC)
    {
        return false;
    }

    if (packet->Version != MISSION_WIFI_VERSION)
    {
        return false;
    }

    return packet->Checksum == Mission_WifiChecksum(packet);
}

#endif
