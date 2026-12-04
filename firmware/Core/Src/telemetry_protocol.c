#include "telemetry_protocol.h"
#include "telemetry_uart.h"
#include "usbd_cdc_if.h"
#include <string.h>
#include <limits.h>
#include <stdio.h>

static uint32_t last_tick;
static char line[256];
/* CDC copies accepted data into its own TX buffer. Keep only the latest
 * unsent sample while USB is busy/disconnected; never block UART. */
static uint8_t usb_pending[256];
static uint16_t usb_length;
static void usb_flush(void)
{
  if (usb_length && CDC_Transmit_FS(usb_pending, usb_length) == USBD_OK)
    usb_length = 0U;
}
/* Integer fixed-point formatting avoids newlib-nano float printf dependency.
 * Round magnitude to nearest (ties away from zero), suppress negative zero. */
static int append(size_t *used, int64_t raw, uint32_t divisor,
                  unsigned decimals, int valid, char delimiter)
{
  size_t available = sizeof(line) - *used;
  int n;
  if (!valid) n = snprintf(line + *used, available, "%s%c", decimals == 6U ? "20.000000" : decimals == 4U ? "20.0000" : "20.00", delimiter);
  else {
    uint64_t magnitude = (uint64_t)(raw < 0 ? -raw : raw);
    magnitude = (magnitude + divisor / 2U) / divisor;
    uint32_t scale = decimals == 6U ? 1000000U : decimals == 4U ? 10000U : 100U;
    n = snprintf(line + *used, available, "%s%lu.%0*lu%c",
        raw < 0 && magnitude ? "-" : "",
        (unsigned long)(magnitude / scale), (int)decimals,
        (unsigned long)(magnitude % scale), delimiter);
  }
  if (n < 0 || (size_t)n >= available) return 0;
  *used += (size_t)n;
  return 1;
}
void TelemetryProtocol_Init(void) { last_tick = 0U; usb_length = 0U; }
void TelemetryProtocol_Service(const TelemetryData *s)
{
  usb_flush();
  if (!s || (uint32_t)(s->uptime_ms-last_tick) < TELEMETRY_PERIOD_MS) return;
  last_tick = s->uptime_ms;
  int bmp = (s->sv & 1U) != 0, ina = (s->sv & 2U) != 0;
  int aht = (s->sv & 4U) != 0;
  int gps = s->gps_fix && s->gps_lat_e7 != INT32_MAX && s->gps_lon_e7 != INT32_MAX
      && s->gps_lat_e7 >= -900000000 && s->gps_lat_e7 <= 900000000
      && s->gps_lon_e7 >= -1800000000 && s->gps_lon_e7 <= 1800000000;
  /* Mean C = (BMP centi-C * 10 + AHT milli-C) / 2000.
   * For two output decimals, divide the summed milli-C by 20. */
  int64_t temperature_sum = (int64_t)s->bmp_centi_c * 10 + s->aht_milli_c;
  size_t used = 0;
  if (!append(&used, temperature_sum,20U,2U,bmp && aht,',')
      || !append(&used,s->pressure_pa,1U,2U,bmp,',') /* Pa -> hPa */
      || !append(&used,s->angle[0],10U,2U,s->attitude_valid,',')
      || !append(&used,s->angle[1],10U,2U,s->attitude_valid,',')
      || !append(&used,s->angle[2],10U,2U,s->attitude_valid,',')
      || !append(&used,s->current_ma10,1U,4U,ina,',') /* A */
      /* Relative altitude is the retained barometric estimate (boot origin
       * zero), not a new pressure measurement at every 10-ms TX tick. */
      || !append(&used,s->altitude_mm,10U,2U,1,',')
      || !append(&used,s->gps_lat_e7,10U,6U,gps,',')
      || !append(&used,s->gps_lon_e7,10U,6U,gps,',')
      || !append(&used,s->voltage_mv,10U,2U,ina,'\r')) return;
  if (used + 1U >= sizeof(line)) return;
  line[used++] = '\n'; line[used] = 0;
  (void)TelemetryUART_Send(line,used,0,0U);
  memcpy(usb_pending, line, used);
  usb_length = (uint16_t)used;
  usb_flush();
}
uint8_t TelemetryProtocol_Event(const uint8_t *data,size_t length)
{
  /* Only CSV sensor rows on TX; RX commands/ESTOP remain unchanged. */
  (void)data; (void)length; return 0U;
}
