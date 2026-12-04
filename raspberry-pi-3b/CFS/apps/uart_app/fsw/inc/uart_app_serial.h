#ifndef UART_APP_SERIAL_H
#define UART_APP_SERIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct
{
    int  FileDescriptor;
    bool Opened;

    char Device[128];

    uint32_t BaudRate;
    char RxBuffer[256];
    size_t RxLength;

} UART_APP_Serial_t;

int UART_APP_SerialOpen(UART_APP_Serial_t* serial, const char* device, uint32_t baud_rate);

void UART_APP_SerialClose(UART_APP_Serial_t* serial);

int UART_APP_SerialReadLine(UART_APP_Serial_t* serial, char* buffer, size_t buffer_size);

int UART_APP_SerialWriteLine(UART_APP_Serial_t* serial, const char* line);

#endif