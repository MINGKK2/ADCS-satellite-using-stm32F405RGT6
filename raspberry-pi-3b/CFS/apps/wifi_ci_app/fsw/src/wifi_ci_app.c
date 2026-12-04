#include "wifi_ci_app.h"
#include "cam_app.h"
#include "cam_app_msgids.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

WIFI_CI_Data_t WIFI_CI_Data;

static int WIFI_CI_OpenSocket(void)
{
    int fd;
    int flags;
    struct sockaddr_in address;

    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
    {
        perror("[WIFI CI APP] socket");
        return -1;
    }

    flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0)
    {
        perror("[WIFI CI APP] fcntl");
        close(fd);
        return -1;
    }

    memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(WIFI_CI_PORT);

    if (bind(fd, (struct sockaddr *)&address, sizeof(address)) < 0)
    {
        perror("[WIFI CI APP] bind");
        close(fd);
        return -1;
    }

    return fd;
}

CFE_Status_t WIFI_CI_Init(void)
{
    CFE_Status_t status;

    memset(&WIFI_CI_Data, 0, sizeof(WIFI_CI_Data));

    WIFI_CI_Data.RunStatus = CFE_ES_RunStatus_APP_RUN;
    WIFI_CI_Data.SocketFd = -1;

    status = CFE_EVS_Register(
        NULL,
        0,
        CFE_EVS_EventFilter_BINARY
    );

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    WIFI_CI_Data.SocketFd = WIFI_CI_OpenSocket();

    if (WIFI_CI_Data.SocketFd < 0)
    {
        printf(
            "[WIFI CI APP] ERROR: Cannot open UDP port %d\n",
            WIFI_CI_PORT
        );
        fflush(stdout);

        CFE_EVS_SendEvent(
            200,
            CFE_EVS_EventType_ERROR,
            "Cannot open UDP command port %d",
            WIFI_CI_PORT
        );

        return CFE_SB_BAD_ARGUMENT;
    }

    printf(
        "[WIFI CI APP] Listening on UDP port %d\n",
        WIFI_CI_PORT
    );
    fflush(stdout);

    CFE_EVS_SendEvent(
        201,
        CFE_EVS_EventType_INFORMATION,
        "WIFI_CI listening on UDP port %d",
        WIFI_CI_PORT
    );

    return CFE_SUCCESS;
}

void WIFI_CI_PublishCommand(const Mission_WifiPacket_t *packet)
{
    Mission_TargetAngleCmd_t command;
    CFE_Status_t status;

    if (packet == NULL)
    {
        return;
    }

    memset(&command, 0, sizeof(command));

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(TARGET_ANGLE_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        printf(
            "[WIFI CI APP] ERROR: CFE_MSG_Init status=%ld\n",
            (long)status
        );
        fflush(stdout);
        return;
    }

    command.Roll = packet->Roll;
    command.Pitch = packet->Pitch;
    command.Yaw = packet->Yaw;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status != CFE_SUCCESS)
    {
        printf(
            "[WIFI CI APP] SB TX ERROR status=%ld\n",
            (long)status
        );
    }
    else
    {
        WIFI_CI_Data.Sequence++;

        printf(
            "[WIFI CI APP] SB TX OK MID=0x%04X "
            "Roll=%.2f Pitch=%.2f Yaw=%.2f\n",
            TARGET_ANGLE_CMD_MID,
            (double)command.Roll,
            (double)command.Pitch,
            (double)command.Yaw
        );
    }

    fflush(stdout);
}


void WIFI_CI_PublishCalibCommand(uint8_t axis)
{
    Mission_CalibStartCmd_t command = {0};

    CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(CALIB_START_CMD_MID),
        sizeof(command)
    );

    command.Axis = axis;

    CFE_Status_t status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader), true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;
        OS_printf("[WIFI_CI CALIB] START axis=%u\n", (unsigned)axis);
    }
    else
    {
        OS_printf("[WIFI_CI CALIB] SB TX failed\n");
    }
}

void WIFI_CI_PublishCaptureCommand(void)
{
    CFE_MSG_CommandHeader_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command),
        CFE_SB_ValueToMsgId(CAM_APP_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf("[WIFI_CI] CAM MSG Init failed\n");
        return;
    }

    status = CFE_MSG_SetFcnCode(
        CFE_MSG_PTR(command),
        CAM_APP_CAPTURE_CC
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf("[WIFI_CI] CAM SetFcnCode failed\n");
        return;
    }

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;
        OS_printf("[WIFI_CI] CAM CAPTURE SB TX OK\n");
    }
    else
    {
        OS_printf(
            "[WIFI_CI] CAM CAPTURE SB TX FAILED: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishCaptureContext(uint32_t sequence)
{
    Mission_CaptureContextMsg_t context = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(context.CommandHeader),
        CFE_SB_ValueToMsgId(MISSION_CAM_CAPTURE_CONTEXT_MID),
        sizeof(context)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf("[WIFI_CI] Capture context init failed\n");
        return;
    }

    context.Sequence = sequence;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(context.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI] Capture context Seq=%lu sent\n",
            (unsigned long)sequence
        );
    }
    else
    {
        OS_printf("[WIFI_CI] Capture context TX failed\n");
    }
}


/*
 * Send capture command received ACK to Ground Station
 */
static void WIFI_CI_SendCaptureAck(
    const struct sockaddr_in *source,
    uint32_t sequence)
{
    struct sockaddr_in destination;
    char message[80];
    int length;
    ssize_t sent;

    if (source == NULL || WIFI_CI_Data.SocketFd < 0)
    {
        return;
    }

    destination = *source;
    destination.sin_port = htons(5002);

    length = snprintf(
        message,
        sizeof(message),
        "CAM_ACK,%lu,RECEIVED\n",
        (unsigned long)sequence
    );

    if (length <= 0 || (size_t)length >= sizeof(message))
    {
        return;
    }

    sent = sendto(
        WIFI_CI_Data.SocketFd,
        message,
        (size_t)length,
        0,
        (struct sockaddr *)&destination,
        sizeof(destination)
    );

    if (sent == (ssize_t)length)
    {
        OS_printf(
            "[WIFI_CI] CAPTURE ACK SENT Seq=%lu\n",
            (unsigned long)sequence
        );
    }
    else
    {
        OS_printf("[WIFI_CI] ACK SEND FAILED\n");
    }
}

static void WIFI_CI_PublishPidCommand(
    uint8_t enabled,
    uint8_t roll,
    uint8_t pitch,
    uint8_t yaw)
{
    Mission_PidCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(PID_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI PID] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Enabled = enabled;

    command.Roll  = roll;
    command.Pitch = pitch;
    command.Yaw   = yaw;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI PID] SB TX OK "
            "Enabled=%u Roll=%u Pitch=%u Yaw=%u\n",
            (unsigned)enabled,
            (unsigned)roll,
            (unsigned)pitch,
            (unsigned)yaw
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI PID] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishZeroYawCommand(uint8_t value)
{
    Mission_ZeroYawCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(ZERO_YAW_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI ZERO_YAW] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI ZERO_YAW] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI ZERO_YAW] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishWorkingCommand(uint8_t value)
{
    Mission_WorkingCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(WORKING_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI WORKING] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI WORKING] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI WORKING] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishChargingCommand(uint8_t value)
{
    Mission_ChargingCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(CHARGING_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI CHARGING] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI CHARGING] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI CHARGING] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishEstopCommand(uint8_t value)
{
    Mission_EstopCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(ESTOP_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI ESTOP] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI ESTOP] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI ESTOP] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishEstopClearCommand(uint8_t value)
{
    Mission_EstopClearCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(ESTOP_CLEAR_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI ESTOP_CLEAR] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI ESTOP_CLEAR] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI ESTOP_CLEAR] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishCalGyroCommand(uint8_t value)
{
    Mission_CalGyroCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(CAL_GYRO_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI CAL_GYRO] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI CAL_GYRO] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI CAL_GYRO] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishCalMagCommand(uint8_t value)
{
    Mission_CalMagCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(CAL_MAG_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI CAL_MAG] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI CAL_MAG] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI CAL_MAG] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishCalAccelStartCommand(uint8_t value)
{
    Mission_CalAccelStartCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(CAL_ACCEL_START_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI CAL_ACCEL_START] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI CAL_ACCEL_START] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI CAL_ACCEL_START] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishCalAccelCaptureCommand(uint8_t value)
{
    Mission_CalAccelCaptureCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(CAL_ACCEL_CAPTURE_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI CAL_ACCEL_CAPTURE] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI CAL_ACCEL_CAPTURE] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI CAL_ACCEL_CAPTURE] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishCalAccelCancelCommand(uint8_t value)
{
    Mission_CalAccelCancelCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(CAL_ACCEL_CANCEL_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI CAL_ACCEL_CANCEL] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Value = value;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI CAL_ACCEL_CANCEL] SB TX OK Value=%u\n",
            (unsigned)value
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI CAL_ACCEL_CANCEL] SB TX failed: %ld\n",
            (long)status
        );
    }
}

static void WIFI_CI_PublishSetAttitudeCommand(
    float roll,
    float pitch,
    float yaw)
{
    Mission_SetAttitudeCmd_t command = {0};
    CFE_Status_t status;

    status = CFE_MSG_Init(
        CFE_MSG_PTR(command.CommandHeader),
        CFE_SB_ValueToMsgId(SET_ATTITUDE_CMD_MID),
        sizeof(command)
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_CI SET_ATTITUDE] CFE_MSG_Init failed: %ld\n",
            (long)status
        );

        return;
    }

    command.Roll  = roll;
    command.Pitch = pitch;
    command.Yaw   = yaw;

    status = CFE_SB_TransmitMsg(
        CFE_MSG_PTR(command.CommandHeader),
        true
    );

    if (status == CFE_SUCCESS)
    {
        WIFI_CI_Data.Sequence++;

        OS_printf(
            "[WIFI_CI SET_ATTITUDE] "
            "SB TX OK Roll=%.2f Pitch=%.2f Yaw=%.2f\n",
            (double)roll,
            (double)pitch,
            (double)yaw
        );
    }
    else
    {
        OS_printf(
            "[WIFI_CI SET_ATTITUDE] SB TX failed: %ld\n",
            (long)status
        );
    }
}

void WIFI_CI_ProcessUdp(void)
{
    Mission_WifiPacket_t packet;
    struct sockaddr_in source;
    socklen_t source_length;
    ssize_t received;

    if (WIFI_CI_Data.SocketFd < 0)
    {
        return;
    }

    memset(&packet, 0, sizeof(packet));
    memset(&source, 0, sizeof(source));

    source_length = sizeof(source);

    received = recvfrom(
        WIFI_CI_Data.SocketFd,
        &packet,
        sizeof(packet),
        0,
        (struct sockaddr *)&source,
        &source_length
    );

    if (received < 0)
    {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
        {
            return;
        }

        printf(
            "[WIFI CI APP] recvfrom ERROR errno=%d\n",
            errno
        );
        fflush(stdout);
        return;
    }

    printf(
        "[WIFI CI APP] UDP received %zd bytes from %s:%u\n",
        received,
        inet_ntoa(source.sin_addr),
        (unsigned)ntohs(source.sin_port)
    );
    fflush(stdout);
    
    
    if (!Mission_WifiValidate(&packet, (size_t)received))
    {
        printf(
            "[WIFI CI APP] INVALID PACKET "
            "size=%zd expected=%zu "
            "magic=0x%04X version=%u\n",
            received,
            sizeof(Mission_WifiPacket_t),
            (unsigned)packet.Magic,
            (unsigned)packet.Version
        );
        fflush(stdout);

        CFE_EVS_SendEvent(
            202,
            CFE_EVS_EventType_ERROR,
            "Invalid UDP command packet"
        );

        return;
    }

//    if (packet.Type != MISSION_WIFI_TYPE_TARGET_ANGLE)
//    {
//        printf(
//            "[WIFI CI APP] Unsupported packet type=%u\n",
//            (unsigned)packet.Type
//        );
//        fflush(stdout);
//        return;
//    }
//
//    printf(
//        "[WIFI CI APP] RX Roll=%.2f Pitch=%.2f Yaw=%.2f "
//        "Seq=%u\n",
//        (double)packet.Roll,
//        (double)packet.Pitch,
//        (double)packet.Yaw,
//        (unsigned)packet.Sequence
//    );
//    fflush(stdout);
//
//    WIFI_CI_PublishCommand(&packet);
      switch (packet.Type)
      {
              // ============================
              // TARGET ROLL / PITCH / YAW
              // ============================
              case MISSION_WIFI_TYPE_TARGET_ANGLE:
      
                  printf(
                      "[WIFI CI APP] RX Roll=%.2f Pitch=%.2f Yaw=%.2f "
                      "Seq=%u\n",
                      (double)packet.Roll,
                      (double)packet.Pitch,
                      (double)packet.Yaw,
                      (unsigned)packet.Sequence
                  );
                  fflush(stdout);
      
                  WIFI_CI_PublishCommand(&packet);
                  break;
      
              // ============================
              // CALIB START ROLL
              // ============================
              case MISSION_WIFI_TYPE_CALIB_ROLL:
      
                  printf("[WIFI CI APP] CALIB START ROLL\n");
                  fflush(stdout);
      
                  WIFI_CI_PublishCalibCommand(
                      MISSION_CALIB_AXIS_ROLL
                  );
                  break;
      
              // ============================
              // CALIB START PITCH
              // ============================
              case MISSION_WIFI_TYPE_CALIB_PITCH:
      
                  printf("[WIFI CI APP] CALIB START PITCH\n");
                  fflush(stdout);
      
                  WIFI_CI_PublishCalibCommand(
                      MISSION_CALIB_AXIS_PITCH
                  );
                  break;
      
              // ============================
              // CALIB START YAW
              // ============================
              case MISSION_WIFI_TYPE_CALIB_YAW:
      
                  printf("[WIFI CI APP] CALIB START YAW\n");
                  fflush(stdout);
      
                  WIFI_CI_PublishCalibCommand(
                      MISSION_CALIB_AXIS_YAW
                  );
                  break;

              // ============================
              // CAMERA CAPTURE REQUEST
              // ============================
              case MISSION_WIFI_TYPE_CAM_CAPTURE:

                  printf("[WIFI CI APP] CAMERA CAPTURE REQUEST\n");
                  fflush(stdout);

                  WIFI_CI_PublishCaptureContext(packet.Sequence);

                  WIFI_CI_PublishCaptureCommand();

                  //Gui ACK ve Ground Station
                  WIFI_CI_SendCaptureAck(&source, packet.Sequence);

                  break;      

                // ============================
                // PID ON
                // ============================
                case MISSION_WIFI_TYPE_PID_ON:

                    printf(
                        "[WIFI CI APP] PID ON "
                        "Roll=%.0f Pitch=%.0f Yaw=%.0f "
                        "Seq=%u\n",
                        (double)packet.Roll,
                        (double)packet.Pitch,
                        (double)packet.Yaw,
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    /*
                     * Chi chap nhan 0 hoac 1 cho tung truc.
                     */
                    if ((packet.Roll != 0.0f && packet.Roll != 1.0f) ||
                        (packet.Pitch != 0.0f && packet.Pitch != 1.0f) ||
                        (packet.Yaw != 0.0f && packet.Yaw != 1.0f))
                    {
                        OS_printf(
                            "[WIFI_CI PID] Invalid axis value\n"
                        );

                        break;
                    }

                    WIFI_CI_PublishPidCommand(
                        1,
                        (uint8_t)packet.Roll,
                        (uint8_t)packet.Pitch,
                        (uint8_t)packet.Yaw
                    );

                    break;


                // ============================
                // PID OFF
                // ============================
                case MISSION_WIFI_TYPE_PID_OFF:

                    printf(
                        "[WIFI CI APP] PID OFF Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishPidCommand(
                        0,
                        0,
                        0,
                        0
                    );

                    break;
            
                // ============================
                // ZERO YAW
                // ============================
                case MISSION_WIFI_TYPE_ZERO_YAW:

                    printf(
                        "[WIFI CI APP] ZERO_YAW "
                        "Value=%.0f Seq=%u\n",
                        (double)packet.Yaw,
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    if (packet.Yaw != 0.0f &&
                        packet.Yaw != 1.0f)
                    {
                        OS_printf(
                            "[WIFI_CI ZERO_YAW] Invalid value %.2f\n",
                            (double)packet.Yaw
                        );

                        break;
                    }

                    WIFI_CI_PublishZeroYawCommand(
                        (uint8_t)packet.Yaw
                    );

                    break;
            
                // ============================
                // WORKING MODE
                // ============================
                case MISSION_WIFI_TYPE_WORKING:

                    printf(
                        "[WIFI CI APP] WORKING REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    /*
                     * Tao xung 0 -> 1 cho STM32
                     */
                    WIFI_CI_PublishWorkingCommand(0);

                    WIFI_CI_PublishWorkingCommand(1);

                    break;
                    
                // ============================
                // CHARGING MODE
                // ============================
                case MISSION_WIFI_TYPE_CHARGING:

                    printf(
                        "[WIFI CI APP] CHARGING REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishChargingCommand(0);

                    WIFI_CI_PublishChargingCommand(1);

                    break;
                // ============================
                // EMERGENCY STOP
                // ============================
                case MISSION_WIFI_TYPE_ESTOP:

                    printf(
                        "[WIFI CI APP] ESTOP REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishEstopCommand(0);

                    WIFI_CI_PublishEstopCommand(1);

                    break;
            
                // ============================
                // EMERGENCY STOP CLEAR
                // ============================
                case MISSION_WIFI_TYPE_ESTOP_CLEAR:

                    printf(
                        "[WIFI CI APP] ESTOP_CLEAR REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishEstopClearCommand(0);
                    WIFI_CI_PublishEstopClearCommand(1);

                    break;
            
                // ============================
                // CALIBRATE GYROSCOPE
                // ============================
                case MISSION_WIFI_TYPE_CAL_GYRO:

                    printf(
                        "[WIFI CI APP] CAL_GYRO REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishCalGyroCommand(0);

                    WIFI_CI_PublishCalGyroCommand(1);

                    break;
            
                // ============================
                // CALIBRATE MAGNETOMETER
                // ============================
                case MISSION_WIFI_TYPE_CAL_MAG:

                    printf(
                        "[WIFI CI APP] CAL_MAG REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishCalMagCommand(0);

                    WIFI_CI_PublishCalMagCommand(1);

                    break;
            
                // ============================
                // CALIBRATE ACCELEROMETER START
                // ============================
                case MISSION_WIFI_TYPE_CAL_ACCEL_START:

                    printf(
                        "[WIFI CI APP] CAL_ACCEL_START REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishCalAccelStartCommand(0);

                    WIFI_CI_PublishCalAccelStartCommand(1);

                    break;
            
                // ============================
                // CALIBRATE ACCELEROMETER CAPTURE
                // ============================
                case MISSION_WIFI_TYPE_CAL_ACCEL_CAPTURE:

                    printf(
                        "[WIFI CI APP] CAL_ACCEL_CAPTURE REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishCalAccelCaptureCommand(0);

                    WIFI_CI_PublishCalAccelCaptureCommand(1);

                    break;
            
                // ============================
                // CALIBRATE ACCELEROMETER CANCEL
                // ============================
                case MISSION_WIFI_TYPE_CAL_ACCEL_CANCEL:

                    printf(
                        "[WIFI CI APP] CAL_ACCEL_CANCEL REQUEST Seq=%u\n",
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishCalAccelCancelCommand(0);

                    WIFI_CI_PublishCalAccelCancelCommand(1);

                    break;
            
                // ============================
                // SET ATTITUDE
                // ============================
                case MISSION_WIFI_TYPE_SET_ATTITUDE:

                    printf(
                        "[WIFI CI APP] SET_ATTITUDE "
                        "Roll=%.2f Pitch=%.2f Yaw=%.2f Seq=%u\n",
                        (double)packet.Roll,
                        (double)packet.Pitch,
                        (double)packet.Yaw,
                        (unsigned)packet.Sequence
                    );

                    fflush(stdout);

                    WIFI_CI_PublishSetAttitudeCommand(
                        packet.Roll,
                        packet.Pitch,
                        packet.Yaw
                    );

                    break;
            
              default:
      
                  printf(
                      "[WIFI CI APP] Unsupported packet type=%u\n",
                      (unsigned)packet.Type
                  );
                  fflush(stdout);
                  break;
      }

}

void WIFI_CI_Main(void)
{
    CFE_Status_t status;

    status = WIFI_CI_Init();

    if (status != CFE_SUCCESS)
    {
        WIFI_CI_Data.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    while (CFE_ES_RunLoop(&WIFI_CI_Data.RunStatus))
    {
        WIFI_CI_ProcessUdp();

        OS_TaskDelay(10);
    }

    if (WIFI_CI_Data.SocketFd >= 0)
    {
        close(WIFI_CI_Data.SocketFd);
    }

    CFE_ES_ExitApp(WIFI_CI_Data.RunStatus);
}
