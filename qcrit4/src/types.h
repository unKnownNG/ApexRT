#ifndef QCRIT_TYPES_H
#define QCRIT_TYPES_H

#include <stdatomic.h>
#include <stdint.h>
#include "qcrit.h"

#define NUM_TASKS 10
#define CANARY_ID 10
#define MAX_CORES 4
#define NS_PER_MS 1000000LL
#define TIME_SCALE 1            /* multiply every period/deadline/base by this if VM noise is too high */

/* analysis */
#define B_NS 200000LL           /* blocking, every task */
#define J_NS 1000000LL          /* release jitter, every task */
#define RTA_MAX_ITER 64
#define KAPPA_STATIC_MILLI 20   /* also the emulated base coupling */
#define KAPPA_MAX_MILLI 200
#define MARGIN_SAFETY_PCT 15
#define MARGIN_OTHER_PCT 5

/* loops */
#define GOV_TICK_MS 50
#define ENF_TICK_MS 20
#define UI_TICK_MS 100
#define LOGGER_FLUSH_MS 500
#define CALIB_MS 4000
#define START_DELAY_MS 300      /* first synchronous release = start + this */

/* detectors */
#define CUSUM_K 0.5
#define CUSUM_H_DEFAULT 5.0
#define CUSUM_G_CAP 10.0
#define Z_CLAMP 4.0
#define SIGMA_FLOOR 0.05
#define SIGMA_CAP 0.30
#define BLANK_JOBS 3
#define EWMA_LAMBDA 0.25
#define EWMA_L 3.0

/* demand window and elevation */
#define WIN_JOBS 16
#define ELEV_GUARD_MILLI 1150
#define ELEV_TRIGGER_MILLI 1100
#define ELEV_CLEAN_MILLI 1050
#define ELEV_MAX_MILLI 4000

/* recovery */
#define RESTORE_DWELL_MS 1000
#define ALARM_QUIET_MS 1000

/* canary */
#define CANARY_PERIOD_MS 100
#define CANARY_CHUNKS 40
#define CANARY_CHUNK_NS 50000LL
#define CANARY_BUF_BYTES (16 * 1024 * 1024)
#define CANARY_HIST 5
#define CANARY_DEADBAND_MILLI 100
#define KAPPA_HOLD_MS 500

/* enforcement */
#define OVERRUN_FACTOR 3        /* exec > 3 x design budget */
#define OVERRUN_CONSEC 3
#define STALL_FACTOR 3          /* no progress for 3 x T + STALL_EXTRA_MS */
#define STALL_EXTRA_MS 50
#define OVR_HOLD_MS 5000
#define GOV_STALL_MS 150
#define SAFETY_MISS_WIN_MS 1000
#define SAFETY_MISS_COUNT 2
#define LATCH_HOLD_MS 5000
#define RUNAWAY_SPIN_MS 2000
#define SPOR_BUDGET_FACTOR 3    /* sporadic budget = 3 x base */
#define SPOR_LOW_PRIO 3
#define SPOR_MAX_REPL 4

/* misc */
#define RING_CAP 256            /* power of two */
#define MEM_SWEEP_BYTES (4 * 1024 * 1024)
#define BURN_CHUNK_NS 200000LL

#define SOLVE_OK 0
#define SOLVE_SAFE 1

typedef struct {
    int32_t task_id;
    uint32_t seq;
    int32_t mode;
    int32_t fallback;
    int64_t release_ns, start_ns, end_ns, exec_ns;
    int32_t miss, overrun, skipped;
} JobRec; /* canary uses task_id = CANARY_ID, exec_ns = median chunk ns */

typedef struct {
    int32_t mode[NUM_TASKS];
} Config;

typedef struct {
    int32_t kappa_milli;
    int32_t elev_milli[NUM_TASKS];
} RtaInputs; /* elev 1000 = none */

typedef struct {
    int64_t rj_ns[NUM_TASKS];      /* R + J, 0 if suspended */
    int64_t slack_ns[NUM_TASKS];   /* D - (R + J) */
    int32_t viol[NUM_TASKS];       /* 1 if slack < margin */
    int32_t n_viol, safety_viol;
} RtaResult;

typedef struct {                   /* one per task, governor-owned */
    double mu, sigma, g, z_ewma;
    int alarm, blank, ncal;
    double sum, sumsq;
} DetState;

extern qcrit_task_spec_t g_spec[NUM_TASKS]; /* read-only after qcrit_start */
extern int g_ntasks, g_ncpu, g_arm, g_mgmt_core;
extern int64_t g_epoch_ns;
extern int64_t g_canary_baseline_ns;
extern int g_canary_noisy;
extern double g_cusum_h;
extern char g_log_dir[128];
extern char g_scenario_name[32];
extern char g_timeline_name[32];

extern int g_core_order[MAX_CORES][NUM_TASKS];
extern int g_core_n[MAX_CORES];

/* Single-writer atomics (Section 2.4 & 13.4) */
extern _Atomic int g_stop;
extern _Atomic int g_cmd_mode[NUM_TASKS];
extern _Atomic int g_fallback[NUM_TASKS];
extern _Atomic int g_ovr_mode[NUM_TASKS];
extern _Atomic int32_t g_abort_epoch[NUM_TASKS];
extern _Atomic int64_t g_inject_ns[NUM_TASKS];
extern _Atomic int g_runaway[NUM_TASKS];
extern _Atomic int g_kappa_event_milli;
extern _Atomic int64_t g_gov_stall_until_ns;
extern _Atomic int64_t g_gov_heartbeat_ns;
extern _Atomic int g_gov_stalled;
extern _Atomic int g_safe_latched;
extern _Atomic uint32_t g_progress[NUM_TASKS];
extern _Atomic int64_t g_last_progress_ns[NUM_TASKS];
extern _Atomic int g_consec_overrun[NUM_TASKS];
extern _Atomic uint32_t g_safety_miss_cnt[NUM_TASKS];
extern _Atomic int64_t g_safety_miss_last_ns[NUM_TASKS];
extern _Atomic int64_t g_ev_work_ns;
extern _Atomic int64_t g_ev_interf_ns;

#endif
