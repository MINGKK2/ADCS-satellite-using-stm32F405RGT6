#include "sun_tracker.h"
#include <assert.h>
#include <math.h>

static void check(const uint16_t adc[4], int high, int roll_sign, int pitch_sign)
{
  float roll = 0.0f, pitch = 0.0f;
  assert(SunTracker_Errors(adc, high, &roll, &pitch));
  assert((roll > 0.0f) - (roll < 0.0f) == roll_sign);
  assert((pitch > 0.0f) - (pitch < 0.0f) == pitch_sign);
  assert(fabsf(roll) <= 1.0f && fabsf(pitch) <= 1.0f);
}

int main(void)
{
  /* ADC order: PC0 bottom-left, PC1 bottom-right,
   * PC2 top-left, PC3 top-right. */
  const uint16_t top_right[4] = {1000, 1000, 1000, 3000};
  const uint16_t top_left[4] = {1000, 1000, 3000, 1000};
  const uint16_t bottom_left[4] = {3000, 1000, 1000, 1000};
  const uint16_t bottom_right[4] = {1000, 3000, 1000, 1000};
  const uint16_t even[4] = {1000, 1000, 1000, 1000};
  const uint16_t dark[4] = {0, 0, 0, 0};
  const uint16_t low_top_right[4] = {3000, 3000, 3000, 1000};
  const uint16_t low_dark[4] = {4095, 4095, 4095, 4095};
  check(top_right, 1, 1, 1);
  check(top_left, 1, -1, 1);
  check(bottom_left, 1, -1, -1);
  check(bottom_right, 1, 1, -1);
  check(even, 1, 0, 0);
  check(top_right, 0, -1, -1);
  check(low_top_right, 0, 1, 1);
  float roll, pitch;
  assert(!SunTracker_Errors(dark, 1, &roll, &pitch));
  assert(!SunTracker_Errors(low_dark, 0, &roll, &pitch));
  return 0;
}
