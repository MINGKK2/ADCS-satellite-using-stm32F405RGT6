#include "cam_app.h"
#include "cam_app_msgids.h"
#include "mission_interface.h"

#include <string.h>

CAM_APP_Data_t CAM_APP_Data;

CFE_Status_t CAM_APP_Init(void)
{
    CFE_Status_t Status;

    memset(&CAM_APP_Data, 0, sizeof(CAM_APP_Data));

    Status = CFE_EVS_Register(NULL, 0, CFE_EVS_EventFilter_BINARY);

    if (Status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog(
            "CAM_APP: CFE_EVS_Register failed, RC=0x%08lX\n",
            (unsigned long)Status);

        return Status;
    }

    Status = CFE_SB_CreatePipe(
        &CAM_APP_Data.CmdPipe,
        CAM_APP_PIPE_DEPTH,
        CAM_APP_PIPE_NAME);

    if (Status != CFE_SUCCESS)
    {
        CFE_EVS_SendEvent(
            CAM_APP_PIPE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: failed to create command pipe, RC=0x%08lX",
            (unsigned long)Status);

        return Status;
    }

    Status = CFE_SB_Subscribe(
        CFE_SB_ValueToMsgId(CAM_APP_CMD_MID),
        CAM_APP_Data.CmdPipe);
	/* Receive capture sequence from WIFI_CI_APP */
	Status = CFE_SB_Subscribe(
    	    CFE_SB_ValueToMsgId(MISSION_CAM_CAPTURE_CONTEXT_MID),
            CAM_APP_Data.CmdPipe
	);

	if (Status != CFE_SUCCESS)
	{
             CFE_EVS_SendEvent(
        	CAM_APP_SUBSCRIBE_ERR_EID,
        	CFE_EVS_EventType_ERROR,
        	"CAM_APP: capture context subscription failed"
    	     );

    	     return Status;
	}

    if (Status != CFE_SUCCESS)
    {
        CFE_EVS_SendEvent(
            CAM_APP_SUBSCRIBE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: command subscription failed, RC=0x%08lX",
            (unsigned long)Status);

        return Status;
    }

    CFE_EVS_SendEvent(
        CAM_APP_INIT_INF_EID,
        CFE_EVS_EventType_INFORMATION,
        "CAM_APP initialized - waiting for commands");

    return CFE_SUCCESS;
}

void CAM_APP_Main(void)
{
    CFE_Status_t     Status;
    CFE_SB_Buffer_t *BufPtr;
    uint32           RunStatus = CFE_ES_RunStatus_APP_RUN;

    Status = CAM_APP_Init();

    if (Status != CFE_SUCCESS)
    {
        RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    while (CFE_ES_RunLoop(&RunStatus) == true)
    {
        Status = CFE_SB_ReceiveBuffer(
            &BufPtr,
            CAM_APP_Data.CmdPipe,
            CFE_SB_PEND_FOREVER);

        if (Status == CFE_SUCCESS)
        {
            CAM_APP_ProcessCommand(BufPtr);
        }
        else
        {
            CFE_EVS_SendEvent(
                CAM_APP_PIPE_ERR_EID,
                CFE_EVS_EventType_ERROR,
                "CAM_APP: CFE_SB_ReceiveBuffer failed, RC=0x%08lX",
                (unsigned long)Status);

            RunStatus = CFE_ES_RunStatus_APP_ERROR;
        }
    }

    CFE_ES_ExitApp(RunStatus);
}
