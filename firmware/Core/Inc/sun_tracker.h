#ifndef SUN_TRACKER_H
#define SUN_TRACKER_H

#include <stdint.h>

/* ADC order is PC0, PC1, PC2, PC3. Physical cross:
 *   PC2 | PC3    (Pitch up)
 *   ----+----
 *   PC0 | PC1    (Roll right)
 * brighter_high selects the voltage-divider polarity. */
static inline int SunTracker_Errors(const uint16_t adc[4], int brighter_high,
                                    float *roll_right, float *pitch_up)
{
  uint32_t light[4], total = 0U;
  for (unsigned i = 0U; i < 4U; i++) {
    if (adc[i] > 4095U) return 0;
    light[i] = brighter_high ? adc[i] : 4095U - adc[i];
    total += light[i];
  }
  if (total < 400U) return 0; /* Too dark to infer a direction. */
  int32_t right_minus_left = (int32_t)(light[3] + light[1])
                           - (int32_t)(light[2] + light[0]);
  int32_t top_minus_bottom = (int32_t)(light[2] + light[3])
                           - (int32_t)(light[0] + light[1]);
  *roll_right = (float)right_minus_left / (float)total;
  *pitch_up = (float)top_minus_bottom / (float)total;
  return 1;
}

#endif
