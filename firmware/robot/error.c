#include "error.h"
#include <stdbool.h>

// rolling average of L+R to track what "normal" looks like
static float baseline_lr = 0.0f;
static bool baseline_valid = false;

// how fast the baseline adapts (lower = slower, more stable)
#define BASELINE_ALPHA 0.02f

// when L+R spikes above 1.2x baseline, thats probably an intersection
// (the cross-wire boosts both inductors at the same time)
#define INTERSECTION_SPIKE_FACTOR 1.2f

// need 15 readings in a row to confirm its a real intersection
#define INTERSECTION_CONFIRM_COUNT 15
static int intersection_spike_count = 0;

float get_baseline_lr(void) {
    return baseline_lr;
}

error_t calc_error(int adc_left, int adc_right, int adc_middle) {
  error_t error_current;
  (void)adc_middle; // middle inductor broke, not using it

  // steering error: normalized so its always between -1 and 1
  int sum_lr = adc_left + adc_right;
  if (sum_lr < 20) {
    error_current.robot_error = 0.0f;
  } else {
    error_current.robot_error = (float)(adc_left - adc_right) / (float)sum_lr;
  }

  // intersection detection using L+R spike above baseline
  float current_lr = (float)sum_lr;

  if (!baseline_valid) {
    baseline_lr = current_lr;
    baseline_valid = true;
    error_current.intersection = false;
    intersection_spike_count = 0;
  } else {
    // is L+R way higher than normal?
    if (baseline_lr > 50.0f && current_lr > baseline_lr * INTERSECTION_SPIKE_FACTOR) {
      intersection_spike_count++;
      if (intersection_spike_count >= INTERSECTION_CONFIRM_COUNT) {
        error_current.intersection = true;
        // main.c handles the cooldown/re-arming
      } else {
        error_current.intersection = false;
      }
      // dont update baseline during spike or itll get messed up
    } else {
      // normal reading, update baseline
      intersection_spike_count = 0;
      error_current.intersection = false;
      baseline_lr = baseline_lr * (1.0f - BASELINE_ALPHA) + current_lr * BASELINE_ALPHA;
    }
  }

  return error_current;
}

