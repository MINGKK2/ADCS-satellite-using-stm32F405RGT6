#include "wifi_to_app.h"
#include "mission_interface.h"

#include <openssl/evp.h>
#include <openssl/rand.h>
#include <openssl/hmac.h>
#include <openssl/crypto.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

WIFI_TO_Data_t WIFI_TO_Data;

static const char* WIFI_TO_LAPTOP_IP = "192.168.152.38";

/*
 * Send final camera capture ACK to Ground Station
 * Format: CAM_ACK,Sequence,SUCCESS/FAILED
 */
static void WIFI_TO_SendCaptureAck(
    const Mission_CaptureResultTlm_t *result)
{
    int sock;
    struct sockaddr_in destination;
    char message[96];
    int length;

    if (result == NULL)
    {
        return;
    }

    sock = socket(AF_INET, SOCK_DGRAM, 0);

    if (sock < 0)
    {
        OS_printf("[WIFI_TO] ACK socket failed\n");
        return;
    }

    memset(&destination, 0, sizeof(destination));

    destination.sin_family = AF_INET;
    destination.sin_port = htons(5002);

    if (inet_pton(
            AF_INET,
            WIFI_TO_LAPTOP_IP,
            &destination.sin_addr) != 1)
    {
        OS_printf("[WIFI_TO] Invalid GS IP\n");
        close(sock);
        OS_printf("[WIFI_TO CAMERA] ACK socket closed\n");
        return;
    }

    length = snprintf(
        message,
        sizeof(message),
        "CAM_ACK,%lu,%s\n",
        (unsigned long)result->Sequence,
        result->Success ? "SUCCESS" : "FAILED"
    );

    if (length > 0 && (size_t)length < sizeof(message))
    {
        ssize_t sent = sendto(
            sock,
            message,
            (size_t)length,
            0,
            (struct sockaddr *)&destination,
            sizeof(destination)
        );

        if (sent == length)
        {
            OS_printf(
                "[WIFI_TO] Capture ACK sent Seq=%lu Status=%s\n",
                (unsigned long)result->Sequence,
                result->Success ? "SUCCESS" : "FAILED"
            );
        }
        else
        {
            OS_printf("[WIFI_TO] Capture ACK send failed\n");
        }
    }

    close(sock);
}

static int WIFI_TO_OpenSocket(void)
{
    return socket(AF_INET, SOCK_DGRAM, 0);
}

/* Convert one hexadecimal character */
static int WIFI_TO_HexDigit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Load master key and derive a telemetry-specific AES key */
static int WIFI_TO_LoadTelemetryKey(unsigned char key[32])
{
    FILE *file;
    char hex[128];
    unsigned char master[32] = {0};
    const unsigned char label[] = "cfs-telemetry-v1";
    unsigned int out_length = 0;
    int ok = 0;

    file = fopen("/home/adcs1/.cam_image_key", "r");

    if (file == NULL)
        return 0;

    if (fgets(hex, sizeof(hex), file) == NULL)
    {
        fclose(file);
        return 0;
    }

    fclose(file);

    hex[strcspn(hex, "\r\n")] = '\0';

    if (strlen(hex) != 64)
        return 0;

    for (int i = 0; i < 32; i++)
    {
        int hi = WIFI_TO_HexDigit(hex[2 * i]);
        int lo = WIFI_TO_HexDigit(hex[2 * i + 1]);

        if (hi < 0 || lo < 0)
        {
            OPENSSL_cleanse(master, sizeof(master));
            return 0;
        }

        master[i] = (unsigned char)((hi << 4) | lo);
    }

    if (HMAC(
            EVP_sha256(),
            master,
            sizeof(master),
            label,
            sizeof(label) - 1,
            key,
            &out_length) != NULL &&
        out_length == 32)
    {
        ok = 1;
    }

    OPENSSL_cleanse(master, sizeof(master));
    return ok;
}


/* Encrypt the original telemetry message using AES-256-GCM */
static int WIFI_TO_EncryptTelemetry(
    const unsigned char *message,
    int message_length,
    unsigned char *messagehash,
    size_t messagehash_capacity)
{
    static unsigned char key[32];
    static int key_ready = 0;

    EVP_CIPHER_CTX *ctx;
    int encrypted_length = 0;
    int final_length = 0;
    int aad_length = 0;
    int result = -1;

    if (message == NULL || messagehash == NULL ||
        message_length <= 0 ||
        messagehash_capacity < (size_t)message_length + 32)
    {
        return -1;
    }

    if (!key_ready)
    {
        if (!WIFI_TO_LoadTelemetryKey(key))
        {
            OS_printf("[WIFI_TO] Cannot load AES key\n");
            return -1;
        }

        key_ready = 1;
    }

    /*
     * Message format:
     * TLM1 (4 bytes) | nonce (12 bytes)
     * | ciphertext (N bytes) | tag (16 bytes)
     */

    memcpy(messagehash, "TLM1", 4);

    if (RAND_bytes(messagehash + 4, 12) != 1)
        return -1;

    ctx = EVP_CIPHER_CTX_new();

    if (ctx == NULL)
        return -1;

    do
    {
        if (EVP_EncryptInit_ex(
                ctx, EVP_aes_256_gcm(),
                NULL, NULL, NULL) != 1)
            break;

        if (EVP_CIPHER_CTX_ctrl(
                ctx, EVP_CTRL_GCM_SET_IVLEN,
                12, NULL) != 1)
            break;

        if (EVP_EncryptInit_ex(
                ctx, NULL, NULL,
                key, messagehash + 4) != 1)
            break;

        /* Authenticate protocol identifier */
        if (EVP_EncryptUpdate(
                ctx, NULL, &aad_length,
                messagehash, 4) != 1)
            break;

        /* Encrypt the telemetry CSV */
        if (EVP_EncryptUpdate(
                ctx,
                messagehash + 16,
                &encrypted_length,
                message,
                message_length) != 1)
            break;

        if (EVP_EncryptFinal_ex(
                ctx,
                messagehash + 16 + encrypted_length,
                &final_length) != 1)
            break;

        int ciphertext_length =
            encrypted_length + final_length;

        if (EVP_CIPHER_CTX_ctrl(
                ctx,
                EVP_CTRL_GCM_GET_TAG,
                16,
                messagehash + 16 + ciphertext_length) != 1)
            break;

        result = 16 + ciphertext_length + 16;

    } while (0);

    EVP_CIPHER_CTX_free(ctx);

    return result;
}

void WIFI_TO_SendLatestTelemetry(void)
{
    char message[256];
    struct sockaddr_in destination;
    ssize_t sent;
    int length;

    if (!WIFI_TO_Data.HaveTelemetry || WIFI_TO_Data.SocketFd < 0)
    {
        return;
    }

    /* Chuyen 10 thong so telemetry thanh chuoi CSV */
    length = snprintf(
        message,
        sizeof(message),
        "%.2f,%.2f,%.2f,%.2f,%.2f,"
        "%.2f,%.2f,%.6f,%.6f,%.2f\n",

        (double)WIFI_TO_Data.LatestTelemetry.Temperature,
        (double)WIFI_TO_Data.LatestTelemetry.Pressure,

        (double)WIFI_TO_Data.LatestTelemetry.Roll,
        (double)WIFI_TO_Data.LatestTelemetry.Pitch,
        (double)WIFI_TO_Data.LatestTelemetry.Yaw,

        (double)WIFI_TO_Data.LatestTelemetry.Voltage,
        (double)WIFI_TO_Data.LatestTelemetry.RelativeAltitude,

        (double)WIFI_TO_Data.LatestTelemetry.Latitude,
        (double)WIFI_TO_Data.LatestTelemetry.Longitude,

        (double)WIFI_TO_Data.LatestTelemetry.RemainingEnergy
    );

    if (length < 0 || length >= (int)sizeof(message))
    {
        CFE_EVS_SendEvent(
            304,
            CFE_EVS_EventType_ERROR,
            "Failed to format telemetry CSV"
        );
        return;
    }

    memset(&destination, 0, sizeof(destination));

    destination.sin_family = AF_INET;
    destination.sin_port = htons(MISSION_WIFI_TO_PORT);

    if (inet_pton(AF_INET, WIFI_TO_LAPTOP_IP,
                  &destination.sin_addr) != 1)
    {
        CFE_EVS_SendEvent(
            300,
            CFE_EVS_EventType_ERROR,
            "Invalid telemetry destination IP"
        );
        return;
    }

    
    /* Encrypt message and send messagehash */
    {
        unsigned char messagehash[sizeof(message) + 32];

        int messagehash_length = WIFI_TO_EncryptTelemetry(
            (const unsigned char *)message,
            length,
            messagehash,
            sizeof(messagehash)
        );

        if (messagehash_length < 0)
        {
            OS_printf("[WIFI_TO] Encryption failed\n");
            return;
        }

        sent = sendto(
            WIFI_TO_Data.SocketFd,
            messagehash,
            (size_t)messagehash_length,
            0,
            (struct sockaddr *)&destination,
            sizeof(destination)
        );

        if (sent != (ssize_t)messagehash_length)
        {
            OS_printf("[WIFI_TO] Encrypted telemetry TX failed\n");
        }
        else
        {
            OS_printf("[WIFI_TO] Encrypted telemetry sent\n");
        }

        return;
    }



    sent = sendto(
        WIFI_TO_Data.SocketFd,
        message,
        (size_t)length,
        0,
        (struct sockaddr*)&destination,
        sizeof(destination)
    );

    if (sent != (ssize_t)length)
    {
        CFE_EVS_SendEvent(
            301,
            CFE_EVS_EventType_ERROR,
            "Failed to send telemetry UDP packet"
        );
    }
    else
    {
        printf("[WIFI_TO TX] %s", message);
        fflush(stdout);
    }
}


CFE_Status_t WIFI_TO_Init(void)
{
    CFE_Status_t status;

    memset(&WIFI_TO_Data, 0, sizeof(WIFI_TO_Data));

    WIFI_TO_Data.RunStatus = CFE_ES_RunStatus_APP_RUN;

    WIFI_TO_Data.SocketFd = -1;

    status = CFE_EVS_Register(NULL, 0, CFE_EVS_EventFilter_BINARY);

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    status = CFE_SB_CreatePipe(&WIFI_TO_Data.CommandPipe, WIFI_TO_PIPE_DEPTH, WIFI_TO_PIPE_NAME);

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(STM32_SENSOR_TLM_MID), WIFI_TO_Data.CommandPipe);
    
    /* Subscribe to camera capture result */
    status = CFE_SB_Subscribe(
        CFE_SB_ValueToMsgId(MISSION_CAM_CAPTURE_RESULT_MID),
        WIFI_TO_Data.CommandPipe
    );

    if (status != CFE_SUCCESS)
    {
        OS_printf(
            "[WIFI_TO] Capture result subscription failed: %ld\n",
            (long)status
        );

        return status;
    }
    
    if (status != CFE_SUCCESS)
    {
        return status;
    }

    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(WIFI_TO_WAKEUP_MID), WIFI_TO_Data.CommandPipe);

    if (status != CFE_SUCCESS)
    {
        return status;
    }

    WIFI_TO_Data.SocketFd = WIFI_TO_OpenSocket();

    if (WIFI_TO_Data.SocketFd < 0)
    {
        CFE_EVS_SendEvent(302, CFE_EVS_EventType_ERROR, "Cannot create telemetry UDP socket");

        return CFE_SB_BAD_ARGUMENT;
    }

	
    	

    return CFE_SUCCESS;
}


void WIFI_TO_ProcessPacket(CFE_SB_Buffer_t* buffer)
{
    CFE_SB_MsgId_t message_id;
    CFE_MSG_Size_t message_size;

    if (buffer == NULL)
    {
        return;
    }

    CFE_MSG_GetMsgId(&buffer->Msg, &message_id);
    
    /*Xu ly ket qua chup anh tu CAM_APP */
    if (CFE_SB_MsgIdToValue(message_id) == MISSION_CAM_CAPTURE_RESULT_MID)
    {
        const Mission_CaptureResultTlm_t *result;

        if (CFE_MSG_GetSize(&buffer->Msg, &message_size) != CFE_SUCCESS ||
            message_size != sizeof(Mission_CaptureResultTlm_t))
        {
            OS_printf("[WIFI_TO] Invalid capture result size\n");
            return;
        }

        result = (const Mission_CaptureResultTlm_t *)buffer;

        OS_printf(
            "[WIFI_TO CAMERA] Capture result received Seq=%lu Success=%u\n",
            (unsigned long)result->Sequence,
            (unsigned)result->Success
        );

        OS_printf("[WIFI_TO CAMERA] Sending capture ACK...\n");

        WIFI_TO_SendCaptureAck(result);

        OS_printf("[WIFI_TO CAMERA] Capture ACK processing finished\n");

        return;
    }
    
    if (CFE_SB_MsgIdToValue(message_id) == STM32_SENSOR_TLM_MID)
    {
        const Mission_SensorTlm_t* sensor;

        CFE_MSG_GetSize(&buffer->Msg, &message_size);

        if (message_size !=
            (CFE_MSG_Size_t)sizeof(Mission_SensorTlm_t))
        {
            CFE_EVS_SendEvent(
                303,
                CFE_EVS_EventType_ERROR,
                "Invalid telemetry size: %lu",
                (unsigned long)message_size
            );
            return;
        }

        sensor = (const Mission_SensorTlm_t*)buffer;

        /* Luu toan bo 10 thong so telemetry */
        WIFI_TO_Data.LatestTelemetry = *sensor;

        WIFI_TO_Data.HaveTelemetry = true;

        /* In du lieu nhan duoc tu UART_APP */
        printf(
            "[WIFI_TO RX] "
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

            (double)WIFI_TO_Data.LatestTelemetry.Temperature,
            (double)WIFI_TO_Data.LatestTelemetry.Pressure,

            (double)WIFI_TO_Data.LatestTelemetry.Roll,
            (double)WIFI_TO_Data.LatestTelemetry.Pitch,
            (double)WIFI_TO_Data.LatestTelemetry.Yaw,

            (double)WIFI_TO_Data.LatestTelemetry.Voltage,
            (double)WIFI_TO_Data.LatestTelemetry.RelativeAltitude,

            (double)WIFI_TO_Data.LatestTelemetry.Latitude,
            (double)WIFI_TO_Data.LatestTelemetry.Longitude,

            (double)WIFI_TO_Data.LatestTelemetry.RemainingEnergy
        );

        fflush(stdout);
    }
    else if (CFE_SB_MsgIdToValue(message_id) == WIFI_TO_WAKEUP_MID)
    {
        printf("[WIFI WAKEUP]\n");
        fflush(stdout);
        if (WIFI_TO_Data.HaveTelemetry)
        {
            WIFI_TO_SendLatestTelemetry();
        }
    }
}


void WIFI_TO_Main(void)
{
    CFE_Status_t     status;
    CFE_SB_Buffer_t* buffer;

    status = WIFI_TO_Init();

    if (status != CFE_SUCCESS)
    {
        WIFI_TO_Data.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    while (CFE_ES_RunLoop(&WIFI_TO_Data.RunStatus))
    {
        status = CFE_SB_ReceiveBuffer(&buffer, WIFI_TO_Data.CommandPipe, CFE_SB_PEND_FOREVER);

        if (status == CFE_SUCCESS)
        {
            WIFI_TO_ProcessPacket(buffer);
        }
    }

    if (WIFI_TO_Data.SocketFd >= 0)
    {
        close(WIFI_TO_Data.SocketFd);
    }

    CFE_ES_ExitApp(WIFI_TO_Data.RunStatus);
}
