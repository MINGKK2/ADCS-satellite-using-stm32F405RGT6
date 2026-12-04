#ifndef UART_APP_H
#define UART_APP_H

#include "cfe.h"
#include "cfe_es.h"
#include "cfe_evs.h"
#include "cfe_msg.h"
#include "cfe_sb.h"
#include "mission_interface.h"
#include "uart_app_serial.h"


#define UART_APP_WAKEUP_PIPE_NAME  "UART_WAKEUP_PIPE"
#define UART_APP_COMMAND_PIPE_NAME "UART_COMMAND_PIPE"

#define UART_APP_WAKEUP_PIPE_DEPTH  4
#define UART_APP_COMMAND_PIPE_DEPTH 16

#define UART_APP_SERIAL_DEVICE "/dev/ttyUSB0"
#define UART_APP_SERIAL_BAUD   115200

typedef struct
{
    /*
     * Phiên bản cFS của bạn định nghĩa:
     * CFE_ES_RunLoop(uint32 *RunStatus)
     */
    uint32 RunStatus;

    CFE_SB_PipeId_t WakeupPipe;
    CFE_SB_PipeId_t CommandPipe;

    UART_APP_Serial_t Serial;

    Mission_SensorTlm_t SensorTlm;

    uint32 WakeupCount;
    uint32 CommandCount;
    uint32 TelemetryCount;
    bool SensorValid;

} UART_APP_Data_t;

extern UART_APP_Data_t UART_APP_Data;

void UART_APP_Main(void);

CFE_Status_t UART_APP_Init(void);

void UART_APP_ProcessWakeup(void);

void UART_APP_DrainCommands(void);

void UART_APP_ProcessTargetAngle(CFE_SB_Buffer_t* buffer);

void UART_APP_ProcessCalibStart(CFE_SB_Buffer_t* buffer);
#endif