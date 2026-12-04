#ifndef CAM_APP_H
#define CAM_APP_H

#include "cfe.h"
#include <stdbool.h>

#define CAM_APP_PIPE_NAME  "CAM_CMD_PIPE"
#define CAM_APP_PIPE_DEPTH 10

#define CAM_APP_NOOP_CC     0
#define CAM_APP_RESET_CC    1
#define CAM_APP_CAPTURE_CC  4

#define CAM_APP_INIT_INF_EID       1
#define CAM_APP_NOOP_INF_EID       2
#define CAM_APP_RESET_INF_EID      3
#define CAM_APP_CAPTURE_INF_EID    4

#define CAM_APP_CAPTURE_ERR_EID    5
#define CAM_APP_CMD_ERR_EID        6
#define CAM_APP_PIPE_ERR_EID       7
#define CAM_APP_SUBSCRIBE_ERR_EID  8
#define CAM_APP_LEN_ERR_EID        9

typedef struct
{
    CFE_SB_PipeId_t CmdPipe;

    uint32 CmdCounter;
    uint32 ErrCounter;
    uint32 CaptureCounter;

} CAM_APP_Data_t;

extern CAM_APP_Data_t CAM_APP_Data;

void CAM_APP_Main(void);
CFE_Status_t CAM_APP_Init(void);

void CAM_APP_ProcessCommand(const CFE_SB_Buffer_t *BufPtr);

bool CAM_APP_Capture(void);

#endif
