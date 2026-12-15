#ifndef QCRIT_HARDWARE_H
#define QCRIT_HARDWARE_H

#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>

int64_t hw_now_ns(void);
int     hw_num_cpus(void);
int     hw_bind_self(int core);
int     hw_set_fifo(int prio);
int     hw_set_sporadic(int prio, int64_t budget_ns, int64_t period_ns);
int64_t hw_cpu_time_ns(void);
void    hw_sleep_until_ns(int64_t t);
void    hw_calibrate(void);
void    hw_burn(int type, int64_t ns, uint8_t *buf, size_t bytes,
                const _Atomic int32_t *abort_epoch, int32_t epoch0);
void    hw_led_set(int r, int y, int g);
void    hw_led_get(int *r, int *y, int *g);
void    hw_noise_floor(int period_ms, int secs);
int     hw_selftest(void);

#endif
