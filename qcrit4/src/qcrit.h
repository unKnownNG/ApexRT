#ifndef QCRIT_H
#define QCRIT_H

#include <stdint.h>

#define QCRIT_MAX_TASKS 10
#define QCRIT_MAX_CORES 4

enum { MODE_FULL = 0, MODE_REDUCED = 1, MODE_MINIMAL = 2, MODE_SUSPENDED = 3, NUM_MODES = 4 };
enum { TIER_BG = 0, TIER_LOW = 1, TIER_HIGH = 2, TIER_SAFETY = 3 };
enum { WORK_COMPUTE = 0, WORK_MEMORY = 1 };
enum { ARM_NATIVE = 0, ARM_GOVERNOR = 1, ARM_EWMA = 2 };
enum { GOV_CALIBRATING = 0, GOV_NOMINAL = 1, GOV_DEGRADED = 2, GOV_SAFE_STATE = 3 };
enum { CAUSE_NONE = 0, CAUSE_WORKLOAD = 1, CAUSE_INTERFERENCE = 2, CAUSE_BOTH = 3 };

typedef struct {
    int32_t budget_scale_milli;   /* 1000, 500, 250, 0 */
    int32_t mem_intensity;        /* 0..3 */
    int32_t loss;                 /* 0..1000, functionality lost in this mode */
} qcrit_mode_spec_t;

/* work_ns: synthetic work for the emulated platform. Real apps ignore it. */
typedef void (*qcrit_job_fn)(void *ctx, int mode, int fallback, int64_t work_ns);

typedef struct {
    const char *name;
    int tier, prio, core;
    int64_t period_ns, deadline_ns, base_ns;   /* deadline <= period */
    int max_mode;                              /* deepest mode the governor may pick */
    int dep;                                   /* task id this one depends on, -1 none */
    int work_type;                             /* WORK_COMPUTE or WORK_MEMORY */
    qcrit_mode_spec_t mode[NUM_MODES];
    qcrit_job_fn job;
    void *ctx;
} qcrit_task_spec_t;

typedef struct {
    int arm;              /* ARM_* */
    double cusum_h;       /* default CUSUM_H_DEFAULT */
    const char *log_dir;  /* default /tmp/qcrit3 */
    const char *scenario_name; /* summary metadata */
    const char *timeline_name; /* summary metadata */
} qcrit_config_t;

typedef struct {
    int64_t t_ms;
    int state, cause, gov_stalled, safe_latched, calibrating;
    int32_t kappa_milli, canary_ratio_milli, loss_pct;
    int32_t core_util_pct[QCRIT_MAX_CORES];
    int ntasks;
    struct {
        int mode, fallback, alarm;
        int64_t exec_ns, resp_ns, cert_slack_ns;   /* cert = from RTA on current config */
        int64_t jobs, misses, overruns;
    } task[QCRIT_MAX_TASKS];
    int led_r, led_y, led_g;
} qcrit_snapshot_t;

int  qcrit_init(const qcrit_config_t *cfg);
int  qcrit_register_task(const qcrit_task_spec_t *spec);   /* returns task id, ids are 0,1,2... */
int  qcrit_start(void);      /* analysis, calibration, threads */
void qcrit_stop(void);       /* sets stop flag, joins, flushes logs, writes summary */
int  qcrit_get_snapshot(qcrit_snapshot_t *out);
int  qcrit_get_events(char lines[][96], int max);          /* newest last; returns count */
int  qcrit_stop_requested(void);
void qcrit_request_stop(void);
int  qcrit_selftest(void);

/* test hooks (demo only) */
void qcrit_burn(int64_t work_ns);
void qcrit_inject_work(int task, int64_t extra_ns);        /* 0 clears */
void qcrit_inject_interference(int kappa_event_milli);     /* 0 clears */
void qcrit_inject_runaway(int task);
void qcrit_inject_gov_stall(int ms);
void qcrit_clear_injections(void);
void qcrit_log_event(const char *src, const char *msg);

#endif
