#include "cam_packetizer.h"

#include <arpa/inet.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>


static uint32_t CAM_PACKETIZER_CRC32(
    const uint8_t *Data,
    size_t Length)
{
    uint32_t Crc = 0xFFFFFFFFu;
    size_t i;
    int Bit;

    for (i = 0; i < Length; i++)
    {
        Crc ^= Data[i];

        for (Bit = 0; Bit < 8; Bit++)
        {
            if ((Crc & 1u) != 0)
            {
                Crc = (Crc >> 1) ^ 0xEDB88320u;
            }
            else
            {
                Crc >>= 1;
            }
        }
    }

    return Crc ^ 0xFFFFFFFFu;
}


int CAM_PACKETIZER_PacketizeFile(
    const char *ImagePath,
    CAM_PACKET_Result_t *Result)
{
    FILE *ImageFile;
    FILE *PacketFile;

    struct stat FileInfo;

    uint8_t Payload[CAM_PACKET_PAYLOAD_SIZE];

    size_t BytesRead;

    uint32_t ImageId;
    uint32_t Sequence;
    uint32_t TotalPackets;

    CAM_PACKET_Header_t Header;

    char PacketRoot[256];
    char PacketDir[256];
    char PacketPath[512];


    if (ImagePath == NULL || Result == NULL)
    {
        return -1;
    }


    if (stat(ImagePath, &FileInfo) != 0)
    {
        return -2;
    }


    if (FileInfo.st_size <= 0 ||
        (uint64_t)FileInfo.st_size > UINT32_MAX)
    {
        return -3;
    }


    ImageFile = fopen(ImagePath, "rb");

    if (ImageFile == NULL)
    {
        return -4;
    }


    /*
     * Image ID tam thoi duoc tao bang CRC32 cua duong dan anh.
     * Do ten anh co timestamp nen moi anh se co duong dan khac nhau.
     */
    ImageId = CAM_PACKETIZER_CRC32(
        (const uint8_t *)ImagePath,
        strlen(ImagePath));


    TotalPackets =
        ((uint32_t)FileInfo.st_size +
         CAM_PACKET_PAYLOAD_SIZE - 1) /
        CAM_PACKET_PAYLOAD_SIZE;


    snprintf(
        PacketRoot,
        sizeof(PacketRoot),
        "/home/adcs1/camera_packets");


    if (mkdir(PacketRoot, 0775) != 0 &&
        errno != EEXIST)
    {
        fclose(ImageFile);
        return -5;
    }


    snprintf(
        PacketDir,
        sizeof(PacketDir),
        "%s/%08X",
        PacketRoot,
        ImageId);


    if (mkdir(PacketDir, 0775) != 0 &&
        errno != EEXIST)
    {
        fclose(ImageFile);
        return -6;
    }


    for (Sequence = 1;
         Sequence <= TotalPackets;
         Sequence++)
    {
        BytesRead = fread(
            Payload,
            1,
            CAM_PACKET_PAYLOAD_SIZE,
            ImageFile);


        if (BytesRead == 0)
        {
            fclose(ImageFile);
            return -7;
        }


        memset(&Header, 0, sizeof(Header));


        Header.magic = htonl(CAM_PACKET_MAGIC);

        Header.version = CAM_PACKET_VERSION;


        if (Sequence == 1)
        {
            Header.flags |= CAM_PACKET_FLAG_FIRST;
        }


        if (Sequence == TotalPackets)
        {
            Header.flags |= CAM_PACKET_FLAG_LAST;
        }


        Header.header_size =
            htons((uint16_t)sizeof(CAM_PACKET_Header_t));

        Header.image_id =
            htonl(ImageId);

        Header.sequence =
            htonl(Sequence);

        Header.total_packets =
            htonl(TotalPackets);

        Header.file_size =
            htonl((uint32_t)FileInfo.st_size);

        Header.payload_length =
            htons((uint16_t)BytesRead);

        Header.payload_crc32 =
            htonl(
                CAM_PACKETIZER_CRC32(
                    Payload,
                    BytesRead));


        snprintf(
            PacketPath,
            sizeof(PacketPath),
            "%s/packet_%05u.bin",
            PacketDir,
            Sequence);


        PacketFile = fopen(PacketPath, "wb");

        if (PacketFile == NULL)
        {
            fclose(ImageFile);
            return -8;
        }


        if (fwrite(
                &Header,
                1,
                sizeof(Header),
                PacketFile) != sizeof(Header))
        {
            fclose(PacketFile);
            fclose(ImageFile);
            return -9;
        }


        if (fwrite(
                Payload,
                1,
                BytesRead,
                PacketFile) != BytesRead)
        {
            fclose(PacketFile);
            fclose(ImageFile);
            return -10;
        }


        fclose(PacketFile);
    }


    fclose(ImageFile);


    Result->ImageId      = ImageId;
    Result->TotalPackets = TotalPackets;
    Result->FileSize     = (uint32_t)FileInfo.st_size;


    snprintf(
        Result->OutputDirectory,
        sizeof(Result->OutputDirectory),
        "%s",
        PacketDir);


    return 0;
}
