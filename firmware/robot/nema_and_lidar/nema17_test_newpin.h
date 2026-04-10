#ifndef NEMA17_TEST_NEWPIN_H
#define NEMA17_TEST_NEWPIN_H

// call once at startup to set up PB0/PB1
void nema17_init(void);

// returns current stepper angle in tenths of degrees (e.g. 450 = 45.0 deg)
int nema17_get_angle_tenths(void);

// called from TIM6 ISR at 4kHz, handles stepping
void nema17_tick(void);

// how many full back-and-forth sweeps have completed
unsigned int nema17_get_sweep_count(void);

#endif