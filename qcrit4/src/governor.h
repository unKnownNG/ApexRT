#ifndef QCRIT_GOVERNOR_H
#define QCRIT_GOVERNOR_H

#include <stdint.h>

typedef struct {
    int total_jobs;
    int safety_misses;
    int high_misses;
    int other_misses;
    int total_overruns;
    double mean_loss_pct;
    int max_loss_pct;
    int degrade_cnt;
    int recover_cnt;
    int safe_entries;
    int ramp_detect_ms;
    int interf_detect_ms;
} GovSummary;

void gov_reset_state(void);
int  governor_start(void);
void governor_stop(void);
void gov_get_summary(GovSummary *out);
int  governor_selftest(void);

#endif
