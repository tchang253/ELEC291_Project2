#ifndef ERROR_H
#define ERROR_H

#include <stdbool.h>

#define ADC_MAX 4095.0
#define INTERSECTION_THRESHOLD 3500  // not used anymore but keeping for reference

// holds the current steering error and whether we're at an intersection
typedef struct{
    float robot_error; // -1.0 to 1.0, how far off center we are
    bool intersection; // true if we just hit an intersection
}error_t;


// takes raw ADC readings from left, right, middle inductors
// returns normalized error and intersection flag
error_t calc_error(int adc_left, int adc_right, int adc_middle);

// get the current rolling average of L+R (used for turn logic)
float get_baseline_lr(void);


#endif // ERROR_H