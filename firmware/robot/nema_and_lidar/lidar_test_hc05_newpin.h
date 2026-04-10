#ifndef LIDAR_TEST_HC05_NEWPIN_H
#define LIDAR_TEST_HC05_NEWPIN_H

void lidar_init(void);
void lidar_update(void);

#define ALERT_CLEAR 0
#define ALERT_WARNING 1
#define ALERT_CRITICAL 2

extern volatile int alert_mode;

#endif