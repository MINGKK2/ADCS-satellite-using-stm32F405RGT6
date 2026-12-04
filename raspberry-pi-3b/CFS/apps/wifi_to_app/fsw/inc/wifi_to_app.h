#ifndef WIFI_TO_APP_H
#define WIFI_TO_APP_H

#include "cfe.h"
#include "cfe_es.h"
#include "cfe_evs.h"
#include "cfe_sb.h"
#include "mission_interface.h"


#define WIFI_TO_PIPE_NAME  "WIFI_TO_PIPE"
#define WIFI_TO_PIPE_DEPTH 16

typedef struct
{
    uint32 RunStatus;

    CFE_SB_PipeId_t CommandPipe;

    int SocketFd;

    bool HaveTelemetry;

    uint32 Sequence;

    Mission_SensorTlm_t LatestTelemetry;

} WIFI_TO_Data_t;

extern WIFI_TO_Data_t WIFI_TO_Data;

void WIFI_TO_Main(void);

CFE_Status_t WIFI_TO_Init(void);

void WIFI_TO_ProcessPacket(CFE_SB_Buffer_t* buffer);

void WIFI_TO_SendLatestTelemetry(void);

#endif