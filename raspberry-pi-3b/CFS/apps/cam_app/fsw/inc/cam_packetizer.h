#ifndef CAM_PACKETIZER_H
#define CAM_PACKETIZER_H

#include <stdint.h>

#define CAM_PACKET_MAGIC        0x43414D50u   /* "CAMP" */
#define CAM_PACKET_VERSION      1
#define CAM_PACKET_PAYLOAD_SIZE 1024

#define CAM_PACKET_FLAG_FIRST   0x01
#define CAM_PACKET_FLAG_LAST    0x02

typedef struct __attribute__((packed))
{
    uint32_t magic;            /* CAMP */
    uint8_t  version;
    uint8_t  flags;
    uint16_t header_size;

    uint32_t image_id;

    uint32_t sequence;         /* 1 ... total_packets */
    uint32_t total_packets;

    uint32_t file_size;

    uint16_t payload_length;
    uint16_t reserved;

    uint32_t payload_crc32;

} CAM_PACKET_Header_t;

typedef struct
{
    uint32_t ImageId;
    uint32_t TotalPackets;
    uint32_t FileSize;

    char OutputDirectory[256];

} CAM_PACKET_Result_t;

int CAM_PACKETIZER_PacketizeFile(
    const char *ImagePath,
    CAM_PACKET_Result_t *Result);

#endif
