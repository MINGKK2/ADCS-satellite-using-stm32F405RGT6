#ifndef WIFI_CI_APP_H
#define WIFI_CI_APP_H

#include "cfe.h"
#include "cfe_es.h"
#include "cfe_evs.h"
#include "cfe_sb.h"
#include "mission_interface.h"


#define WIFI_CI_PORT 5000

typedef struct
{
    uint32 RunStatus;

    int SocketFd;

    uint32 Sequence;

} WIFI_CI_Data_t;

extern WIFI_CI_Data_t WIFI_CI_Data;

void WIFI_CI_Main(void);

CFE_Status_t WIFI_CI_Init(void);

void WIFI_CI_ProcessUdp(void);

void WIFI_CI_PublishCommand(const Mission_WifiPacket_t* packet);

void WIFI_CI_PublishCalibCommand(uint8_t axis);

#endif