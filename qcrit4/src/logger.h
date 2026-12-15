#ifndef QCRIT_LOGGER_H
#define QCRIT_LOGGER_H

#include <stdint.h>

enum {
    LOG_FILE_JOBS      = 0,
    LOG_FILE_DECISIONS = 1,
    LOG_FILE_EVENTS    = 2
};

int      logger_start(const char *dir);
void     log_row(int file, const char *line);
void     log_stop(void);
uint32_t log_get_dropped(void);
void     log_write_summary(const char *scenario, const char *timeline, const char *arm,
                           double duration_s, int total_jobs, int safety_misses,
                           int high_misses, int other_misses, int total_overruns,
                           int degrade_steps, int restore_steps, int safe_entries,
                           double mean_loss_pct, int ramp_detect_ms,
                           int interf_detect_ms);

#endif
