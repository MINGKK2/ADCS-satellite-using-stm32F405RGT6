#include "uart_app_serial.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

static speed_t UART_APP_SerialGetSpeed(uint32_t baud_rate)
{
    switch (baud_rate)
    {
        case 9600:
            return B9600;

        case 19200:
            return B19200;

        case 38400:
            return B38400;

        case 57600:
            return B57600;

        case 115200:
            return B115200;

        default:
            return B115200;
    }
}

int UART_APP_SerialOpen(UART_APP_Serial_t* serial, const char* device, uint32_t baud_rate)
{
    struct termios options;

    if (serial == NULL || device == NULL)
    {
        return -1;
    }

    memset(serial, 0, sizeof(*serial));

    serial->FileDescriptor = -1;
    serial->BaudRate       = baud_rate;

    serial->FileDescriptor = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);

    if (serial->FileDescriptor < 0)
    {
        return -1;
    }

    if (tcgetattr(serial->FileDescriptor, &options) != 0)
    {
        close(serial->FileDescriptor);
        serial->FileDescriptor = -1;
        return -1;
    }

    cfsetispeed(&options, UART_APP_SerialGetSpeed(baud_rate));

    cfsetospeed(&options, UART_APP_SerialGetSpeed(baud_rate));

    options.c_cflag |= CLOCAL;
    options.c_cflag |= CREAD;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;

#ifdef CRTSCTS
    options.c_cflag &= ~CRTSCTS;
#endif

    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    options.c_oflag &= ~OPOST;

    if (tcsetattr(serial->FileDescriptor, TCSANOW, &options) != 0)
    {
        close(serial->FileDescriptor);
        serial->FileDescriptor = -1;
        return -1;
    }

    snprintf(serial->Device, sizeof(serial->Device), "%s", device);

    serial->Opened = true;

    return 0;
}

void UART_APP_SerialClose(UART_APP_Serial_t* serial)
{
    if (serial == NULL)
    {
        return;
    }

    if (serial->Opened && serial->FileDescriptor >= 0)
    {
        close(serial->FileDescriptor);
    }

    serial->FileDescriptor = -1;
    serial->Opened         = false;
}

int UART_APP_SerialReadLine(UART_APP_Serial_t* serial, char* buffer, size_t buffer_size)
{
    char ch;
    ssize_t result;

    if (serial == NULL || buffer == NULL || buffer_size < 2 || !serial->Opened)
    {
        return -1;
    }

    while (1)
    {
        result = read(serial->FileDescriptor, &ch, 1);

        if (result == 1)
        {
            if (ch == '\r' || ch == '\n')
            {
                if (serial->RxLength == 0)
                {
                    continue;
                }

                size_t count = serial->RxLength;
                if (count >= buffer_size)
                {
                    serial->RxLength = 0;
                    return -1;
                }

                memcpy(buffer, serial->RxBuffer, count);
                buffer[count] = '\0';
                serial->RxLength = 0;
                return (int)count;
            }

            if (serial->RxLength >= sizeof(serial->RxBuffer) - 1)
            {
                serial->RxLength = 0;
                return -1;
            }

            serial->RxBuffer[serial->RxLength++] = ch;
        }
        else if (result == 0 ||
                 (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)))
        {
            return 0;
        }
        else if (result < 0 && errno == EINTR)
        {
            continue;
        }
        else
        {
            return -1;
        }
    }
}

int UART_APP_SerialWriteLine(UART_APP_Serial_t* serial, const char* line)
{
    char output[256];
    int  length;

    if (serial == NULL || line == NULL || !serial->Opened)
    {
        return -1;
    }

    length = snprintf(output, sizeof(output), "%s\n", line);

    if (length <= 0 || length >= (int)sizeof(output))
    {
        return -1;
    }

    return (int)write(serial->FileDescriptor, output, (size_t)length);
}