#include "uart_app.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>

UART_APP_Data_t UART_APP_Data;

static void UART_APP_ProcessPidCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessZeroYawCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessWorkingCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessChargingCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessEstopCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessEstopClearCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessCalGyroCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessCalMagCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessCalAccelStartCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessCalAccelCaptureCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessCalAccelCancelCommand(
    CFE_SB_Buffer_t *buffer
);

static void UART_APP_ProcessSetAttitudeCommand(
    CFE_SB_Buffer_t *buffer
);

static bool UART_APP_ParseSensorLine(
    const char* line,
    Mission_SensorTlm_t* sensor)
{
    int result;

    if (line == NULL || sensor == NULL)
    {
        return false;
    }

    result = sscanf(
        line,
        "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
        &sensor->Temperature,
        &sensor->Pressure,
        &sensor->Roll,
        &sensor->Pitch,
        &sensor->Yaw,
        &sensor->Voltage,
        &sensor->RelativeAltitude,
        &sensor->Latitude,
        &sensor->Longitude,
        &sensor->RemainingEnergy
    );

    return result == 10;
}

static void __attribute__((unused)) UART_APP_CreateSimulatedTelemetry(void)
{
    UART_APP_Data.SensorTlm.Temperature =
        25.0f + ((float)(UART_APP_Data.WakeupCount % 10) * 0.1f);

    UART_APP_Data.SensorTlm.Pressure = 1.25f;

    UART_APP_Data.SensorTlm.Roll  = 1.0f;
    UART_APP_Data.SensorTlm.Pitch = 1.0f;
    UART_APP_Data.SensorTlm.Yaw =
        (float)(UART_APP_Data.WakeupCount % 360);

    UART_APP_Data.SensorTlm.Voltage = 1.4f;

    UART_APP_Data.SensorTlm.RelativeAltitude = 1.5f;

    UART_APP_Data.SensorTlm.Latitude = 1.0285f;
    UART_APP_Data.SensorTlm.Longitude = 1.8542f;

    UART_APP_Data.SensorTlm.RemainingEnergy = 1.0f;
}

CFE_Status_t UART_APP_Init(void)
{
    CFE_Status_t status;

    memset(&UART_APP_Data, 0, sizeof(UART_APP_Data));

    UART_APP_Data.RunStatus = CFE_ES_RunStatus_APP_RUN;

    UART_APP_Data.Serial.FileDescriptor = -1;

    status = CFE_EVS_Register(NULL, 0, CFE_EVS_EventFilter_BINARY);

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    status = CFE_SB_CreatePipe(&UART_APP_Data.WakeupPipe, UART_APP_WAKEUP_PIPE_DEPTH, UART_APP_WAKEUP_PIPE_NAME);

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    status = CFE_SB_CreatePipe(&UART_APP_Data.CommandPipe, UART_APP_COMMAND_PIPE_DEPTH, UART_APP_COMMAND_PIPE_NAME);

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(UART_APP_WAKEUP_MID), UART_APP_Data.WakeupPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(TARGET_ANGLE_CMD_MID), UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(CALIB_START_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(PID_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(ZERO_YAW_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {   
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(WORKING_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(CHARGING_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(ESTOP_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(ESTOP_CLEAR_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(CAL_GYRO_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(CAL_MAG_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(CAL_ACCEL_START_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(CAL_ACCEL_CAPTURE_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(CAL_ACCEL_CANCEL_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
    
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SET_ATTITUDE_CMD_MID),UART_APP_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }
        
    if (UART_APP_SerialOpen(&UART_APP_Data.Serial, UART_APP_SERIAL_DEVICE, UART_APP_SERIAL_BAUD) != 0)
    {
        CFE_EVS_SendEvent(100, CFE_EVS_EventType_INFORMATION, "UART unavailable; simulated telemetry enabled");
    }
    else
    {
        CFE_EVS_SendEvent(101, CFE_EVS_EventType_INFORMATION, "UART device opened: %s", UART_APP_SERIAL_DEVICE);
    }

    return CFE_SUCCESS;
}

static void UART_APP_PollSerial(void)
{
    char line[256];
    int result;
    int count = 0;

    /* Limit work per iteration so command and wakeup pipes remain responsive. */
    while (count++ < 16)
    {
        result = UART_APP_SerialReadLine(&UART_APP_Data.Serial, line, sizeof(line));
        if (result == 0)
        {
            break;
        }
        if (result < 0)
        {
            if (UART_APP_Data.Serial.Opened)
            {
                printf("[UART_APP] Serial read error or line too long\n");
                fflush(stdout);
            }
            break;
        }

        printf("[UART RX] %s\n", line);
        fflush(stdout);

        if (UART_APP_ParseSensorLine(line, &UART_APP_Data.SensorTlm))
        {
           UART_APP_Data.SensorValid = true;
           printf("[UART PARSED] "
                  "T=%.2f "
                  "P=%.2f "
                  "Roll=%.2f "
                  "Pitch=%.2f "
                  "Yaw=%.2f "
                  "Voltage=%.2f "
                  "Altitude=%.2f "
                  "Lat=%.6f "
                  "Lon=%.6f "
                  "Energy=%.2f\n",

          (double)UART_APP_Data.SensorTlm.Temperature,
          (double)UART_APP_Data.SensorTlm.Pressure,

          (double)UART_APP_Data.SensorTlm.Roll,
          (double)UART_APP_Data.SensorTlm.Pitch,
          (double)UART_APP_Data.SensorTlm.Yaw,

          (double)UART_APP_Data.SensorTlm.Voltage,
          (double)UART_APP_Data.SensorTlm.RelativeAltitude,

          (double)UART_APP_Data.SensorTlm.Latitude,
          (double)UART_APP_Data.SensorTlm.Longitude,

          (double)UART_APP_Data.SensorTlm.RemainingEnergy);
           fflush(stdout);
        }
        else
        {
           UART_APP_Data.SensorValid = false;
           CFE_EVS_SendEvent(102, CFE_EVS_EventType_ERROR,
                      "Invalid sensor line: %s", line);
        }
    }
}
void UART_APP_ProcessWakeup(void)
{
    float temperature;
    float pressure;
    float roll;
    float pitch;
    float yaw;

    float voltage;
    float relative_altitude;
    float latitude;
    float longitude;
    float remaining_energy;

    UART_APP_Data.WakeupCount++;
    OS_printf("[UART WAKEUP] Count=%lu\n",(unsigned long)UART_APP_Data.WakeupCount);
    if (!UART_APP_Data.SensorValid)
    {
//        UART_APP_CreateSimulatedTelemetry();
          return;
    }

    /* Luu du lieu truoc khi khoi tao cFS message */
    temperature = UART_APP_Data.SensorTlm.Temperature;
    pressure    = UART_APP_Data.SensorTlm.Pressure;
    roll        = UART_APP_Data.SensorTlm.Roll;
    pitch       = UART_APP_Data.SensorTlm.Pitch;
    yaw         = UART_APP_Data.SensorTlm.Yaw;

    voltage           = UART_APP_Data.SensorTlm.Voltage;
    relative_altitude = UART_APP_Data.SensorTlm.RelativeAltitude;
    latitude          = UART_APP_Data.SensorTlm.Latitude;
    longitude         = UART_APP_Data.SensorTlm.Longitude;
    remaining_energy  = UART_APP_Data.SensorTlm.RemainingEnergy;

    /* Khoi tao message header */
    CFE_MSG_Init(
        CFE_MSG_PTR(UART_APP_Data.SensorTlm.TelemetryHeader),
        CFE_SB_ValueToMsgId(STM32_SENSOR_TLM_MID),
        sizeof(UART_APP_Data.SensorTlm)
    );

    /* Khoi phuc du lieu cam bien */
    UART_APP_Data.SensorTlm.Temperature = temperature;
    UART_APP_Data.SensorTlm.Pressure    = pressure;
    UART_APP_Data.SensorTlm.Roll        = roll;
    UART_APP_Data.SensorTlm.Pitch       = pitch;
    UART_APP_Data.SensorTlm.Yaw         = yaw;

    UART_APP_Data.SensorTlm.Voltage          = voltage;
    UART_APP_Data.SensorTlm.RelativeAltitude = relative_altitude;
    UART_APP_Data.SensorTlm.Latitude         = latitude;
    UART_APP_Data.SensorTlm.Longitude        = longitude;
    UART_APP_Data.SensorTlm.RemainingEnergy  = remaining_energy;

    printf(
        "[UART TX] "
        "T=%.2f P=%.2f "
        "Roll=%.2f Pitch=%.2f Yaw=%.2f "
        "Voltage=%.2f Altitude=%.2f "
        "Lat=%.6f Lon=%.6f Energy=%.2f\n",

        (double)UART_APP_Data.SensorTlm.Temperature,
        (double)UART_APP_Data.SensorTlm.Pressure,
        (double)UART_APP_Data.SensorTlm.Roll,
        (double)UART_APP_Data.SensorTlm.Pitch,
        (double)UART_APP_Data.SensorTlm.Yaw,

        (double)UART_APP_Data.SensorTlm.Voltage,
        (double)UART_APP_Data.SensorTlm.RelativeAltitude,
        (double)UART_APP_Data.SensorTlm.Latitude,
        (double)UART_APP_Data.SensorTlm.Longitude,
        (double)UART_APP_Data.SensorTlm.RemainingEnergy
    );

    fflush(stdout);

    CFE_SB_TransmitMsg(
        CFE_MSG_PTR(UART_APP_Data.SensorTlm.TelemetryHeader),
        true
    );

    UART_APP_Data.TelemetryCount++;
    UART_APP_Data.SensorValid = false;
}

//void UART_APP_DrainCommands(void)
//{
//    CFE_Status_t status;
//    CFE_SB_Buffer_t *buffer;
//
//    while (true)
//    {
//        status = CFE_SB_ReceiveBuffer(
//            &buffer,
//            UART_APP_Data.CommandPipe,
//            CFE_SB_POLL
//        );
//
//        if (status != CFE_SUCCESS)
//        {
//            break;
//        }
//
//        UART_APP_ProcessTargetAngle(buffer);
//    }
//}

void UART_APP_DrainCommands(void)
{
    CFE_Status_t status;
    CFE_SB_Buffer_t *buffer;
    CFE_SB_MsgId_t msg_id;

    while (true)
    {
        status = CFE_SB_ReceiveBuffer(
            &buffer,
            UART_APP_Data.CommandPipe,
            CFE_SB_POLL
        );

        if (status != CFE_SUCCESS)
        {
            break;
        }

        status = CFE_MSG_GetMsgId(
            &buffer->Msg,
            &msg_id
        );

        if (status != CFE_SUCCESS)
        {
            OS_printf("[UART APP] Cannot get Message ID\n");
            continue;
        }

        switch (CFE_SB_MsgIdToValue(msg_id))
        {
            case TARGET_ANGLE_CMD_MID:
                UART_APP_ProcessTargetAngle(buffer);
                break;

            case CALIB_START_CMD_MID:
                UART_APP_ProcessCalibStart(buffer);
                break;

            case PID_CMD_MID:
                UART_APP_ProcessPidCommand(buffer);
                break;

            case ZERO_YAW_CMD_MID:
                UART_APP_ProcessZeroYawCommand(buffer);
                break;
                
            case WORKING_CMD_MID:
                UART_APP_ProcessWorkingCommand(buffer);
                break;

            case CHARGING_CMD_MID:

                UART_APP_ProcessChargingCommand(buffer);

                break;

            case ESTOP_CMD_MID:

                UART_APP_ProcessEstopCommand(buffer);

                break;

            case ESTOP_CLEAR_CMD_MID:

                UART_APP_ProcessEstopClearCommand(buffer);

                break;

            case CAL_GYRO_CMD_MID:

                UART_APP_ProcessCalGyroCommand(buffer);

                break;

            case CAL_MAG_CMD_MID:

                UART_APP_ProcessCalMagCommand(buffer);

                break;

            case CAL_ACCEL_START_CMD_MID:

                UART_APP_ProcessCalAccelStartCommand(buffer);

                break;

            case CAL_ACCEL_CAPTURE_CMD_MID:

                UART_APP_ProcessCalAccelCaptureCommand(buffer);

                break;

            case CAL_ACCEL_CANCEL_CMD_MID:

                UART_APP_ProcessCalAccelCancelCommand(buffer);

                break;

            case SET_ATTITUDE_CMD_MID:

                UART_APP_ProcessSetAttitudeCommand(buffer);

                break;

            default:
                OS_printf(
                    "[UART APP] Unknown command MID=0x%04X\n",
                    (unsigned)CFE_SB_MsgIdToValue(msg_id)
                );
                break;
        }
    }
}


void UART_APP_ProcessTargetAngle(CFE_SB_Buffer_t *buffer)
{
    CFE_SB_MsgId_t message_id;
    CFE_Status_t status;
    const Mission_TargetAngleCmd_t *command;
    char line[128];
    int sent;
    size_t expected;

    if (buffer == NULL)
    {
        return;
    }

    status = CFE_MSG_GetMsgId(&buffer->Msg, &message_id);

    if (status != CFE_SUCCESS)
    {
        printf(
            "[UART CMD TX] ERROR: Cannot read message ID\n"
        );
        fflush(stdout);
        return;
    }

    if (CFE_SB_MsgIdToValue(message_id) != TARGET_ANGLE_CMD_MID)
    {
        return;
    }

    command = (const Mission_TargetAngleCmd_t *)buffer;

    printf(
        "[UART CMD RX] Roll=%.3f Pitch=%.3f Yaw=%.3f\n",
        (double)command->Roll,
        (double)command->Pitch,
        (double)command->Yaw
    );
    fflush(stdout);

    snprintf(
        line,
        sizeof(line),
        "%.3f,%.3f,%.3f",
        (double)command->Roll,
        (double)command->Pitch,
        (double)command->Yaw
    );

    expected = strlen(line) + 1; /* Them newline */

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        printf(
            "[UART CMD TX] ERROR: Cannot send "
            "Roll=%.3f Pitch=%.3f Yaw=%.3f\n",
            (double)command->Roll,
            (double)command->Pitch,
            (double)command->Yaw
        );
    }
    else if ((size_t)sent != expected)
    {
        printf(
            "[UART CMD TX] PARTIAL WRITE "
            "bytes=%d expected=%zu\n",
            sent,
            expected
        );
    }
    else
    {
        UART_APP_Data.CommandCount++;

        printf(
            "[UART CMD TX] Roll=%.3f Pitch=%.3f Yaw=%.3f "
            "bytes=%d\n",
            (double)command->Roll,
            (double)command->Pitch,
            (double)command->Yaw,
            sent
        );
    }

    fflush(stdout);
}




void UART_APP_ProcessCalibStart(CFE_SB_Buffer_t* buffer)
{
    const Mission_CalibStartCmd_t* command;
    const char* line = NULL;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_CalibStartCmd_t*)buffer;

    switch (command->Axis)
    {
        case MISSION_CALIB_AXIS_ROLL:
            line = "CALIB_START,ROLL";
            break;

        case MISSION_CALIB_AXIS_PITCH:
            line = "CALIB_START,PITCH";
            break;

        case MISSION_CALIB_AXIS_YAW:
            line = "CALIB_START,YAW";
            break;

        default:
            OS_printf("[UART CALIB] Invalid axis\n");
            return;
    }

    if (UART_APP_SerialWriteLine(&UART_APP_Data.Serial, line) < 0)
    {
        OS_printf("[UART CALIB] Serial TX failed\n");
    }
    else
    {
        UART_APP_Data.CommandCount++;
        OS_printf("[UART CALIB TX] %s\n", line);
    }
}

static void UART_APP_ProcessPidCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_PidCmd_t *command;

    char line[64];

    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_PidCmd_t *)buffer;

    /*
     * Validate
     */
    if (command->Enabled > 1 ||
        command->Roll > 1 ||
        command->Pitch > 1 ||
        command->Yaw > 1)
    {
        OS_printf(
            "[UART PID] Invalid PID command\n"
        );

        return;
    }

    /*
     * PID ON
     */
    if (command->Enabled == 1)
    {
        snprintf(
            line,
            sizeof(line),
            "PID = %u,%u,%u\\",
            (unsigned)command->Roll,
            (unsigned)command->Pitch,
            (unsigned)command->Yaw
        );
    }

    /*
     * PID OFF
     */
    else
    {
        snprintf(
            line,
            sizeof(line),
            "PID= 0,0,0\\"
        );
    }

    OS_printf(
        "[UART PID RX] "
        "Enabled=%u Roll=%u Pitch=%u Yaw=%u\n",
        (unsigned)command->Enabled,
        (unsigned)command->Roll,
        (unsigned)command->Pitch,
        (unsigned)command->Yaw
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART PID] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART PID TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessZeroYawCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_ZeroYawCmd_t *command;
    char line[32];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_ZeroYawCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART ZERO_YAW] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "ZERO_YAW=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART ZERO_YAW RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART ZERO_YAW] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART ZERO_YAW TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessWorkingCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_WorkingCmd_t *command;

    char line[32];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_WorkingCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART WORKING] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "MODE,WORKING=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART WORKING RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART WORKING] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART WORKING TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessChargingCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_ChargingCmd_t *command;

    char line[32];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_ChargingCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART CHARGING] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "MODE,CHARGING=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART CHARGING RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART CHARGING] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART CHARGING TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessEstopCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_EstopCmd_t *command;

    char line[32];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_EstopCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART ESTOP] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "ESTOP=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART ESTOP RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART ESTOP] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART ESTOP TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessEstopClearCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_EstopClearCmd_t *command;

    char line[32];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_EstopClearCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART ESTOP_CLEAR] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "ESTOP_CLEAR=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART ESTOP_CLEAR RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART ESTOP_CLEAR] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART ESTOP_CLEAR TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessCalGyroCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_CalGyroCmd_t *command;

    char line[32];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_CalGyroCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART CAL_GYRO] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "CAL_GYRO=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART CAL_GYRO RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART CAL_GYRO] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART CAL_GYRO TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessCalMagCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_CalMagCmd_t *command;

    char line[32];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_CalMagCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART CAL_MAG] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "CAL_MAG=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART CAL_MAG RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART CAL_MAG] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART CAL_MAG TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessCalAccelStartCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_CalAccelStartCmd_t *command;

    char line[40];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_CalAccelStartCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART CAL_ACCEL_START] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "CAL_ACCEL_START=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART CAL_ACCEL_START RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART CAL_ACCEL_START] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART CAL_ACCEL_START TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessCalAccelCaptureCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_CalAccelCaptureCmd_t *command;

    char line[40];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_CalAccelCaptureCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART CAL_ACCEL_CAPTURE] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "CAL_ACCEL_CAPTURE=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART CAL_ACCEL_CAPTURE RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART CAL_ACCEL_CAPTURE] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART CAL_ACCEL_CAPTURE TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessCalAccelCancelCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_CalAccelCancelCmd_t *command;

    char line[40];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_CalAccelCancelCmd_t *)buffer;

    if (command->Value > 1)
    {
        OS_printf(
            "[UART CAL_ACCEL_CANCEL] Invalid value=%u\n",
            (unsigned)command->Value
        );

        return;
    }

    snprintf(
        line,
        sizeof(line),
        "CAL_ACCEL_CANCEL=%u\\",
        (unsigned)command->Value
    );

    OS_printf(
        "[UART CAL_ACCEL_CANCEL RX] Value=%u\n",
        (unsigned)command->Value
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART CAL_ACCEL_CANCEL] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART CAL_ACCEL_CANCEL TX] %s bytes=%d\n",
        line,
        sent
    );
}

static void UART_APP_ProcessSetAttitudeCommand(
    CFE_SB_Buffer_t *buffer)
{
    const Mission_SetAttitudeCmd_t *command;

    char line[96];
    int sent;

    if (buffer == NULL)
    {
        return;
    }

    command = (const Mission_SetAttitudeCmd_t *)buffer;

    snprintf(
        line,
        sizeof(line),
        "SET_ATTITUDE=%.2f,%.2f,%.2f\\",
        (double)command->Roll,
        (double)command->Pitch,
        (double)command->Yaw
    );

    OS_printf(
        "[UART SET_ATTITUDE RX] "
        "Roll=%.2f Pitch=%.2f Yaw=%.2f\n",
        (double)command->Roll,
        (double)command->Pitch,
        (double)command->Yaw
    );

    sent = UART_APP_SerialWriteLine(
        &UART_APP_Data.Serial,
        line
    );

    if (sent < 0)
    {
        OS_printf(
            "[UART SET_ATTITUDE] Serial TX failed\n"
        );

        return;
    }

    UART_APP_Data.CommandCount++;

    OS_printf(
        "[UART SET_ATTITUDE TX] %s bytes=%d\n",
        line,
        sent
    );
}

void UART_APP_Main(void)
{
    CFE_Status_t status;
    CFE_SB_Buffer_t* buffer;

    status = UART_APP_Init();
    if (status != CFE_SUCCESS)
    {
        printf("[UART_APP] Init failed, CFE status=%ld\\n", (long)status);
        fflush(stdout);
        UART_APP_Data.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    while (CFE_ES_RunLoop(&UART_APP_Data.RunStatus))
    {
        /* Never block forever: UART data may arrive without a SCH wakeup. */
        UART_APP_PollSerial();

        while ((status = CFE_SB_ReceiveBuffer(
                    &buffer, UART_APP_Data.WakeupPipe, CFE_SB_POLL)) == CFE_SUCCESS)
        {
            UART_APP_ProcessWakeup();
        }

        UART_APP_DrainCommands();
        usleep(1000); /* Poll UART approximately every 10 ms. */
    }

    UART_APP_SerialClose(&UART_APP_Data.Serial);
    CFE_ES_ExitApp(UART_APP_Data.RunStatus);
}
