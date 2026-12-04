#include "cam_app.h"
#include "cam_packetizer.h"
#include "mission_interface.h"

#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <time.h>


/* Trang thai luu JPEG cua lan chup gan nhat */
static bool CAM_APP_LastJpegSaved = false;

/* Store GS capture command sequence */
static uint32_t CAM_APP_PendingGSSeq = 0;
static bool CAM_APP_HasPendingGSSeq = false;

/*
 * Publish camera capture result to Software Bus
 */
static void CAM_APP_PublishCaptureResult(
    uint32_t sequence,
    bool success)
{
    Mission_CaptureResultTlm_t result = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(result.TelemetryHeader),
        CFE_SB_ValueToMsgId(MISSION_CAM_CAPTURE_RESULT_MID),
        sizeof(result)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf("[CAM_APP] Capture result init failed\n");
        return;
    }

    result.Sequence = sequence;
    result.Success = success ? 1 : 0;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(result.TelemetryHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        OS_printf(
            "[CAM_APP] Capture result sent Seq=%lu Success=%u\n",
            (unsigned long)sequence,
            (unsigned)result.Success
        );
    }
    else
    {
        OS_printf("[CAM_APP] Capture result SB TX failed\n");
    }
}

static bool CAM_APP_VerifyCommandLength(
    const CFE_SB_Buffer_t *BufPtr)
{
    CFE_Status_t   Status;
    CFE_MSG_Size_t ActualSize;

    Status = CFE_MSG_GetSize(
        &BufPtr->Msg,
        &ActualSize);

    if (Status != CFE_SUCCESS)
    {
        CAM_APP_Data.ErrCounter++;

        CFE_EVS_SendEvent(
            CAM_APP_LEN_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: unable to read command length");

        return false;
    }

    if (ActualSize != sizeof(CFE_MSG_CommandHeader_t))
    {
        CAM_APP_Data.ErrCounter++;

        CFE_EVS_SendEvent(
            CAM_APP_LEN_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: invalid command length: %lu expected %lu",
            (unsigned long)ActualSize,
            (unsigned long)sizeof(CFE_MSG_CommandHeader_t));

        return false;
    }

    return true;
}


void CAM_APP_ProcessCommand(
    const CFE_SB_Buffer_t *BufPtr)
{
    CFE_Status_t      Status;
    CFE_MSG_FcnCode_t CommandCode;
    
    /* Handle capture context message */
    {
        CFE_SB_MsgId_t MsgId;
        CFE_MSG_Size_t MsgSize;

        if (CFE_MSG_GetMsgId(&BufPtr->Msg, &MsgId) == CFE_SUCCESS &&
            CFE_SB_MsgIdToValue(MsgId) == MISSION_CAM_CAPTURE_CONTEXT_MID)
        {
            CAM_APP_HasPendingGSSeq = false;

            if (CFE_MSG_GetSize(&BufPtr->Msg, &MsgSize) == CFE_SUCCESS &&
                MsgSize == sizeof(Mission_CaptureContextMsg_t))
            {
                const Mission_CaptureContextMsg_t *Context =
                    (const Mission_CaptureContextMsg_t *)BufPtr;

                CAM_APP_PendingGSSeq = Context->Sequence;
                CAM_APP_HasPendingGSSeq = true;

                OS_printf(
                    "[CAM_APP] Received GS Sequence=%lu\n",
                    (unsigned long)CAM_APP_PendingGSSeq
                );
            }

            return;
        }
    }

    /*
     * Hien tai NOOP, RESET, CAPTURE deu khong co payload,
     * nen kich thuoc message chi bang command header.
     */
    if (!CAM_APP_VerifyCommandLength(BufPtr))
    {
        return;
    }

    Status = CFE_MSG_GetFcnCode(
        &BufPtr->Msg,
        &CommandCode);

    if (Status != CFE_SUCCESS)
    {
        CAM_APP_Data.ErrCounter++;

        CFE_EVS_SendEvent(
            CAM_APP_CMD_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: unable to read command code");

        return;
    }

    switch (CommandCode)
    {
        /*
         * Command Code = 0
         */
        case CAM_APP_NOOP_CC:

            CAM_APP_Data.CmdCounter++;

            CFE_EVS_SendEvent(
                CAM_APP_NOOP_INF_EID,
                CFE_EVS_EventType_INFORMATION,
                "CAM_APP: NOOP command received");

            break;


        /*
         * Command Code = 1
         */
        case CAM_APP_RESET_CC:

            CAM_APP_Data.CmdCounter = 0;
            CAM_APP_Data.ErrCounter = 0;

            CFE_EVS_SendEvent(
                CAM_APP_RESET_INF_EID,
                CFE_EVS_EventType_INFORMATION,
                "CAM_APP: command counters reset");

            break;


        /*
         * Command Code = 2
         */
        case CAM_APP_CAPTURE_CC:

            if (CAM_APP_Capture())
            {
                CAM_APP_Data.CmdCounter++;
            }
            else
            {
                CAM_APP_Data.ErrCounter++;
            }

            /*Gui ket qua chup anh qua Software Bus */
            if (CAM_APP_HasPendingGSSeq)
            {
                CAM_APP_PublishCaptureResult(
                    CAM_APP_PendingGSSeq,
                    CAM_APP_LastJpegSaved
                );

                CAM_APP_HasPendingGSSeq = false;
            }
            else
            {
                OS_printf(
                    "[CAM_APP] Capture completed without GS sequence\n"
                );
            }
            
            break;


        default:

            CAM_APP_Data.ErrCounter++;

            CFE_EVS_SendEvent(
                CAM_APP_CMD_ERR_EID,
                CFE_EVS_EventType_ERROR,
                "CAM_APP: invalid command code: %u",
                (unsigned int)CommandCode);

            break;
    }
}

bool CAM_APP_Capture(void)
{
    char ImagePath[256];
    char Command[512];
    char TimeStamp[64];

    struct stat FileInfo;
    struct timespec Now;
    struct tm TimeInfo;

    int Result;

    /* Reset trang thai truoc moi lan chup */
    CAM_APP_LastJpegSaved = false;  

    /*
     * Lay thoi gian hien tai cua Raspberry Pi
     */
    if (clock_gettime(CLOCK_REALTIME, &Now) != 0)
    {
        CFE_EVS_SendEvent(
            CAM_APP_CAPTURE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: failed to get current time");

        return false;
    }


    /*
     * Chuyen sang thoi gian local
     */
    if (localtime_r(&Now.tv_sec, &TimeInfo) == NULL)
    {
        CFE_EVS_SendEvent(
            CAM_APP_CAPTURE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: failed to convert current time");

        return false;
    }


    /*
     * Tao timestamp:
     * YYYYMMDD_HHMMSS
     */
    if (strftime(
            TimeStamp,
            sizeof(TimeStamp),
            "%Y%m%d_%H%M%S",
            &TimeInfo) == 0)
    {
        CFE_EVS_SendEvent(
            CAM_APP_CAPTURE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: failed to create timestamp");

        return false;
    }


    /*
     * Tao ten file:
     *
     * capture_20261029_134512_123.jpg
     *
     * 123 = milliseconds
     */
    snprintf(
        ImagePath,
        sizeof(ImagePath),
        "/home/adcs1/camera_images/capture_%s_%03ld.jpg",
        TimeStamp,
        Now.tv_nsec / 1000000L);


    /*
     * Tao lenh rpicam
     */
    snprintf(
        Command,
        sizeof(Command),
        "rpicam-still -n -o '%s'",
        ImagePath);


    CFE_EVS_SendEvent(
        CAM_APP_CAPTURE_INF_EID,
        CFE_EVS_EventType_INFORMATION,
        "CAM_APP: CAPTURE command received");


    /*
     * Chup anh
     */
    Result = system(Command);


    if (Result != 0)
    {
        CFE_EVS_SendEvent(
            CAM_APP_CAPTURE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: rpicam-still failed, result=%d",
            Result);

        return false;
    }


    /*
     * Kiem tra file co ton tai
     */
    if (stat(ImagePath, &FileInfo) != 0)
    {
        CFE_EVS_SendEvent(
            CAM_APP_CAPTURE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: image file was not created");

        return false;
    }


    /*
     * Kiem tra file co du lieu
     */
    if (FileInfo.st_size <= 0)
    {
        CFE_EVS_SendEvent(
            CAM_APP_CAPTURE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: image file is empty");

        return false;
    }

   /* JPEG da duoc tao va co du lieu */
   CAM_APP_LastJpegSaved = true;

   OS_printf("[CAM_APP] JPEG SAVED SUCCESSFULLY\n");
/*
 * Chia anh thanh cac packet
 */
{
    CAM_PACKET_Result_t PacketResult;
    int PacketStatus;

    PacketStatus =
        CAM_PACKETIZER_PacketizeFile(
            ImagePath,
            &PacketResult);

    if (PacketStatus != 0)
    {
        CFE_EVS_SendEvent(
            CAM_APP_CAPTURE_ERR_EID,
            CFE_EVS_EventType_ERROR,
            "CAM_APP: packetization failed, RC=%d",
            PacketStatus);

        return false;
    }

    CAM_APP_Data.CaptureCounter++;

    CFE_EVS_SendEvent(
        CAM_APP_CAPTURE_INF_EID,
        CFE_EVS_EventType_INFORMATION,
        "CAM_APP: image packetized ID=%08lX packets=%lu size=%lu",
        (unsigned long)PacketResult.ImageId,
        (unsigned long)PacketResult.TotalPackets,
        (unsigned long)PacketResult.FileSize);
}


CFE_EVS_SendEvent(
    CAM_APP_CAPTURE_INF_EID,
    CFE_EVS_EventType_INFORMATION,
    "CAM_APP: image captured successfully: %s (%ld bytes)",
    ImagePath,
    (long)FileInfo.st_size);

return true;


}

