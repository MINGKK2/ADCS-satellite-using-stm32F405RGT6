#ifndef TELEMETRY_PROTOCOL_H
#define TELEMETRY_PROTOCOL_H
#include "telemetry_data.h"
#include <stddef.h>
#include <stdint.h>
#define TELEMETRY_FIRMWARE_ID "AXIS_FRAME_RP_USB_UART_ASCII10_V20"
#define TELEMETRY_PERIOD_MS 10U
/* Target 100 rows/s; 115200 8N1 allows 11520 ASCII bytes/s.
 * USB CDC and USART1 115200 8N1; ASCII CSV, CRLF, no header/labels/events.
 * Mean temperature C, pressure hPa, Roll/Pitch/Yaw deg, current A,
 * relative altitude m, latitude/longitude deg, bus voltage V.
 * Six decimals for coordinates, four for current, two for other values. Missing data: 20 (20.00 / 20.000000). */
void TelemetryProtocol_Init(void);
void TelemetryProtocol_Service(const TelemetryData *data);
uint8_t TelemetryProtocol_Event(const uint8_t *data,size_t length);
#endif
