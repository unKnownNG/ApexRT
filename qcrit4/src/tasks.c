#include "tasks.h"
#include "ring.h"
#include "rta.h"
#include "hardware.h"
#include "governor.h"
#include "enforcer.h"
#include "logger.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

qcrit_task_spec_t g_spec[NUM_TASKS];
int g_ntasks = 0;
int g_ncpu = 1;
int g_arm = ARM_GOVERNOR;
int g_mgmt_core = 0;
int64_t g_epoch_ns = 0;
int64_t g_canary_baseline_ns = 50000LL;
int g_canary_noisy = 0;
double g_cusum_h = CUSUM_H_DEFAULT;
char g_log_dir[128] = "/tmp/qcrit3";
char g_scenario_name[32] = "f1";
char g_timeline_name[32] = "rain";

int g_core_order[MAX_CORES][NUM_TASKS];
int g_core_n[MAX_CORES];

Ring g_rings[NUM_TASKS + 1];

_Atomic int g_stop = 0;
_Atomic int g_cmd_mode[NUM_TASKS];
_Atomic int g_fallback[NUM_TASKS];
_Atomic int g_ovr_mode[NUM_TASKS];
_Atomic int32_t g_abort_epoch[NUM_TASKS];
_Atomic int64_t g_inject_ns[NUM_TASKS];
_Atomic int g_runaway[NUM_TASKS];
_Atomic int g_kappa_event_milli = 0;
_Atomic int64_t g_gov_stall_until_ns = 0;
_Atomic int64_t g_gov_heartbeat_ns = 0;
_Atomic int g_gov_stalled = 0;
_Atomic int g_safe_latched = 0;
_Atomic uint32_t g_progress[NUM_TASKS];
_Atomic int64_t g_last_progress_ns[NUM_TASKS];
_Atomic int g_consec_overrun[NUM_TASKS];
_Atomic uint32_t g_safety_miss_cnt[NUM_TASKS];
_Atomic int64_t g_safety_miss_last_ns[NUM_TASKS];
_Atomic int64_t g_ev_work_ns = 0;
_Atomic int64_t g_ev_interf_ns = 0;

static uint8_t *g_task_buf[NUM_TASKS];
static uint8_t *g_canary_buf = NULL;
static pthread_t g_task_tids[NUM_TASKS];
static int g_task_started[NUM_TASKS];
static pthread_t g_canary_tid;
static int g_canary_started = 0;

static __thread int tls_task_id = -1;
static __thread int32_t tls_epoch0 = 0;

static int cmp_i64_task(const void *a, const void *b)
{
    int64_t x = *(const int64_t *)a;
    int64_t y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

int tasks_m_other(int core)
{
    int m = 0;
    for (int j = 0; j < g_ntasks; j++) {
        if (g_spec[j].core == core) continue;
        int cmd = atomic_load_explicit(&g_cmd_mode[j], memory_order_acquire);
        int ovr = atomic_load_explicit(&g_ovr_mode[j], memory_order_acquire);
        int eff = (ovr > cmd) ? ovr : cmd;
        if (eff == MODE_SUSPENDED) continue;
        m += g_spec[j].mode[eff].mem_intensity;
    }
    return m;
}

void qcrit_burn(int64_t work_ns)
{
    int id = tls_task_id;
    if (id < 0 || id >= g_ntasks) {
        hw_burn(WORK_COMPUTE, work_ns, NULL, 0, NULL, 0);
        return;
    }
    hw_burn(g_spec[id].work_type, work_ns,
            g_task_buf[id], (g_task_buf[id] != NULL) ? MEM_SWEEP_BYTES : 0U,
            &g_abort_epoch[id], tls_epoch0);
}

static int64_t run_canary_once(int64_t infl_milli)
{
    int64_t chunk_ns = (CANARY_CHUNK_NS * infl_milli) / 1000LL;
    int64_t samples[CANARY_CHUNKS];
    for (int k = 0; k < CANARY_CHUNKS; k++) {
        int64_t t0 = hw_now_ns();
        hw_burn(WORK_MEMORY, chunk_ns, g_canary_buf, CANARY_BUF_BYTES, NULL, 0);
        int64_t t1 = hw_now_ns();
        samples[k] = t1 - t0;
    }
    qsort(samples, CANARY_CHUNKS, sizeof(int64_t), cmp_i64_task);
    return samples[CANARY_CHUNKS / 2];
}

static void *canary_thread(void *arg)
{
    (void)arg;
    (void)hw_bind_self(0);
    (void)hw_set_fifo(5);

    int64_t next = g_epoch_ns;
    uint32_t seq = 0;
    while (!atomic_load_explicit(&g_stop, memory_order_relaxed)) {
        hw_sleep_until_ns(next);
        if (atomic_load_explicit(&g_stop, memory_order_relaxed)) break;

        int m0 = tasks_m_other(0);
        int k_evt = atomic_load_explicit(&g_kappa_event_milli, memory_order_relaxed);
        int64_t infl = 1000LL + (int64_t)(KAPPA_STATIC_MILLI + k_evt) * (int64_t)m0;
        int64_t med = run_canary_once(infl);

        JobRec rec;
        memset(&rec, 0, sizeof(rec));
        rec.task_id = CANARY_ID;
        rec.seq = seq++;
        rec.release_ns = next;
        rec.end_ns = hw_now_ns();
        rec.exec_ns = med;
        (void)ring_push(&g_rings[CANARY_ID], &rec);

        next += (int64_t)CANARY_PERIOD_MS * NS_PER_MS;
        int64_t now = hw_now_ns();
        if (now > next + 2LL * (int64_t)CANARY_PERIOD_MS * NS_PER_MS) {
            int64_t skip = (now - next) / ((int64_t)CANARY_PERIOD_MS * NS_PER_MS) + 1LL;
            next += skip * (int64_t)CANARY_PERIOD_MS * NS_PER_MS;
        }
    }
    return NULL;
}

static void *task_thread(void *arg)
{
    int id = *(int *)arg;
    const qcrit_task_spec_t *sp = &g_spec[id];

    tls_task_id = id;
    (void)hw_bind_self(sp->core);

    if (g_arm == ARM_NATIVE || sp->tier == TIER_SAFETY) {
        (void)hw_set_fifo(sp->prio);
    } else {
        int64_t bud = (int64_t)SPOR_BUDGET_FACTOR * sp->base_ns;
        if (hw_set_sporadic(sp->prio, bud, sp->period_ns) != 0) {
            (void)hw_set_fifo(sp->prio);
        }
    }

    int64_t next = g_epoch_ns;
    uint32_t seq = 0;

    while (!atomic_load_explicit(&g_stop, memory_order_relaxed)) {
        hw_sleep_until_ns(next);
        if (atomic_load_explicit(&g_stop, memory_order_relaxed)) break;

        int64_t start = hw_now_ns();
        int64_t release = next;

        int cmd = atomic_load_explicit(&g_cmd_mode[id], memory_order_acquire);
        int ovr = atomic_load_explicit(&g_ovr_mode[id], memory_order_acquire);
        int mode = (ovr > cmd) ? ovr : cmd;

        if (mode == MODE_SUSPENDED) {
            atomic_store_explicit(&g_last_progress_ns[id], start, memory_order_relaxed);
            atomic_store_explicit(&g_consec_overrun[id], 0, memory_order_relaxed);
            atomic_fetch_add_explicit(&g_progress[id], 1U, memory_order_relaxed);
            next += sp->period_ns;
            continue;
        }

        int32_t epoch0 = atomic_load_explicit(&g_abort_epoch[id], memory_order_acquire);
        tls_epoch0 = epoch0;
        int fb = atomic_load_explicit(&g_fallback[id], memory_order_relaxed);
        int64_t inj = atomic_load_explicit(&g_inject_ns[id], memory_order_relaxed);
        int k_evt = atomic_load_explicit(&g_kappa_event_milli, memory_order_relaxed);

        int64_t scale = sp->mode[mode].budget_scale_milli;
        int64_t work = ((sp->base_ns + inj) * scale) / 1000LL;
        int64_t infl = 1000LL + (int64_t)(KAPPA_STATIC_MILLI + k_evt) * (int64_t)tasks_m_other(sp->core);
        work = (work * infl) / 1000LL;

        int64_t cpu0 = hw_cpu_time_ns();
        if (atomic_exchange_explicit(&g_runaway[id], 0, memory_order_acq_rel) != 0) {
            hw_burn(sp->work_type, (int64_t)RUNAWAY_SPIN_MS * NS_PER_MS,
                    g_task_buf[id], (g_task_buf[id] != NULL) ? MEM_SWEEP_BYTES : 0U,
                    &g_abort_epoch[id], epoch0);
        } else {
            sp->job(sp->ctx, mode, fb, work);
        }
        int64_t cpu1 = hw_cpu_time_ns();
        int64_t end = hw_now_ns();

        int64_t exec_ns = cpu1 - cpu0;
        if (exec_ns < 0) exec_ns = 0;
        int64_t resp_ns = end - release;
        int64_t design_ns = (sp->base_ns * scale) / 1000LL;

        int miss = (resp_ns > sp->deadline_ns) ? 1 : 0;
        int overrun = (design_ns > 0 && exec_ns > (int64_t)OVERRUN_FACTOR * design_ns) ? 1 : 0;

        if (overrun) {
            atomic_fetch_add_explicit(&g_consec_overrun[id], 1, memory_order_relaxed);
        } else {
            atomic_store_explicit(&g_consec_overrun[id], 0, memory_order_relaxed);
        }
        atomic_store_explicit(&g_last_progress_ns[id], end, memory_order_relaxed);
        atomic_fetch_add_explicit(&g_progress[id], 1U, memory_order_relaxed);

        next += sp->period_ns;
        int32_t skipped = 0;
        if (end > next + 2LL * sp->period_ns) {
            int64_t sk = (end - next) / sp->period_ns + 1LL;
            skipped = (int32_t)sk;
            next += sk * sp->period_ns;
        }

        if (sp->tier == TIER_SAFETY && (miss || skipped > 0)) {
            atomic_store_explicit(&g_safety_miss_last_ns[id], end, memory_order_release);
            atomic_fetch_add_explicit(&g_safety_miss_cnt[id], (uint32_t)(miss + skipped), memory_order_release);
        }

        JobRec rec;
        rec.task_id = id;
        rec.seq = seq++;
        rec.mode = mode;
        rec.fallback = fb;
        rec.release_ns = release;
        rec.start_ns = start;
        rec.end_ns = end;
        rec.exec_ns = exec_ns;
        rec.miss = miss;
        rec.overrun = overrun;
        rec.skipped = skipped;
        (void)ring_push(&g_rings[id], &rec);
    }
    return NULL;
}

int qcrit_init(const qcrit_config_t *cfg)
{
    g_ntasks = 0;
    g_ncpu = hw_num_cpus();
    g_mgmt_core = g_ncpu - 1;
    g_arm = cfg ? cfg->arm : ARM_GOVERNOR;
    g_cusum_h = (cfg && cfg->cusum_h > 0.0) ? cfg->cusum_h : CUSUM_H_DEFAULT;
    if (cfg && cfg->log_dir && cfg->log_dir[0]) {
        snprintf(g_log_dir, sizeof(g_log_dir), "%s", cfg->log_dir);
    } else {
        snprintf(g_log_dir, sizeof(g_log_dir), "/tmp/qcrit3");
    }
    if (cfg && cfg->scenario_name && cfg->scenario_name[0]) {
        snprintf(g_scenario_name, sizeof(g_scenario_name), "%s", cfg->scenario_name);
    } else {
        snprintf(g_scenario_name, sizeof(g_scenario_name), "f1");
    }
    if (cfg && cfg->timeline_name && cfg->timeline_name[0]) {
        snprintf(g_timeline_name, sizeof(g_timeline_name), "%s", cfg->timeline_name);
    } else {
        snprintf(g_timeline_name, sizeof(g_timeline_name), "rain");
    }

    g_canary_noisy = 0;
    atomic_store_explicit(&g_stop, 0, memory_order_relaxed);
    atomic_store_explicit(&g_kappa_event_milli, 0, memory_order_relaxed);
    atomic_store_explicit(&g_gov_stall_until_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_gov_heartbeat_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_gov_stalled, 0, memory_order_relaxed);
    atomic_store_explicit(&g_safe_latched, 0, memory_order_relaxed);
    atomic_store_explicit(&g_ev_work_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_ev_interf_ns, 0, memory_order_relaxed);

    for (int i = 0; i < NUM_TASKS; i++) {
        g_task_buf[i] = NULL;
        g_task_started[i] = 0;
        atomic_store_explicit(&g_cmd_mode[i], MODE_FULL, memory_order_relaxed);
        atomic_store_explicit(&g_fallback[i], 0, memory_order_relaxed);
        atomic_store_explicit(&g_ovr_mode[i], MODE_FULL, memory_order_relaxed);
        atomic_store_explicit(&g_abort_epoch[i], 0, memory_order_relaxed);
        atomic_store_explicit(&g_inject_ns[i], 0, memory_order_relaxed);
        atomic_store_explicit(&g_runaway[i], 0, memory_order_relaxed);
        atomic_store_explicit(&g_progress[i], 0U, memory_order_relaxed);
        atomic_store_explicit(&g_last_progress_ns[i], 0, memory_order_relaxed);
        atomic_store_explicit(&g_consec_overrun[i], 0, memory_order_relaxed);
        atomic_store_explicit(&g_safety_miss_cnt[i], 0U, memory_order_relaxed);
        atomic_store_explicit(&g_safety_miss_last_ns[i], 0, memory_order_relaxed);
    }
    for (int i = 0; i < NUM_TASKS + 1; i++) {
        ring_init(&g_rings[i]);
    }
    g_canary_buf = NULL;
    g_canary_started = 0;
    gov_reset_state();
    return 0;
}

int qcrit_register_task(const qcrit_task_spec_t *spec)
{
    if (!spec || g_ntasks >= NUM_TASKS) return -1;
    if (spec->deadline_ns <= 0 || spec->deadline_ns > spec->period_ns) return -1;
    if (spec->job == NULL) return -1;

    qcrit_task_spec_t s = *spec;
    s.core = s.core % g_ncpu;
    if (s.core < 0) s.core = 0;

    for (int i = 0; i < g_ntasks; i++) {
        if (g_spec[i].core == s.core && g_spec[i].prio == s.prio) {
            return -1;
        }
    }

    int id = g_ntasks++;
    g_spec[id] = s;
    return id;
}

static int task_ids[NUM_TASKS];

int qcrit_start(void)
{
    if (g_ncpu < 4) {
        fprintf(stderr, "[WARN] Only %d CPUs detected; results are not valid for the 4-core design.\n",
                g_ncpu);
    }
    (void)hw_bind_self(g_mgmt_core);

    hw_calibrate();
    rta_init();

    for (int i = 0; i < g_ntasks; i++) {
        if (g_spec[i].work_type == WORK_MEMORY) {
            g_task_buf[i] = (uint8_t *)malloc(MEM_SWEEP_BYTES);
            if (!g_task_buf[i]) return -1;
            for (size_t off = 0; off < MEM_SWEEP_BYTES; off += 4096U) {
                g_task_buf[i][off] = (uint8_t)(off & 0xFFU);
            }
        }
    }

    g_canary_buf = (uint8_t *)malloc(CANARY_BUF_BYTES);
    if (!g_canary_buf) return -1;
    for (size_t off = 0; off < CANARY_BUF_BYTES; off += 4096U) {
        g_canary_buf[off] = (uint8_t)(off & 0xFFU);
    }

    int64_t base_runs[20];
    for (int k = 0; k < 20; k++) {
        base_runs[k] = run_canary_once(1000LL);
    }
    qsort(base_runs, 20, sizeof(int64_t), cmp_i64_task);
    g_canary_baseline_ns = (base_runs[10] > 0) ? base_runs[10] : 50000LL;

    g_epoch_ns = hw_now_ns() + (int64_t)START_DELAY_MS * NS_PER_MS;
    for (int i = 0; i < g_ntasks; i++) {
        atomic_store_explicit(&g_last_progress_ns[i], g_epoch_ns, memory_order_relaxed);
    }

    if (logger_start(g_log_dir) != 0) return -1;
    if (governor_start() != 0) return -1;
    if (g_arm != ARM_NATIVE) {
        if (enforcer_start() != 0) return -1;
    }

    for (int i = 0; i < g_ntasks; i++) {
        task_ids[i] = i;
        if (pthread_create(&g_task_tids[i], NULL, task_thread, &task_ids[i]) != 0) {
            return -1;
        }
        g_task_started[i] = 1;
    }
    if (pthread_create(&g_canary_tid, NULL, canary_thread, NULL) != 0) {
        return -1;
    }
    g_canary_started = 1;
    qcrit_log_event("SYS", "QCrit 3.0 started");
    return 0;
}

void qcrit_stop(void)
{
    atomic_store_explicit(&g_stop, 1, memory_order_release);

    for (int i = 0; i < g_ntasks; i++) {
        if (g_task_started[i]) {
            pthread_join(g_task_tids[i], NULL);
            g_task_started[i] = 0;
        }
    }
    if (g_canary_started) {
        pthread_join(g_canary_tid, NULL);
        g_canary_started = 0;
    }
    enforcer_stop();
    governor_stop();

    GovSummary sum;
    gov_get_summary(&sum);
    double dur_s = (g_epoch_ns > 0) ? (double)(hw_now_ns() - g_epoch_ns) / 1e9 : 0.0;
    if (dur_s < 0.0) dur_s = 0.0;

    log_stop();
    const char *arm_s = (g_arm == ARM_NATIVE) ? "native" : (g_arm == ARM_EWMA ? "ewma" : "governor");
    log_write_summary(g_scenario_name, g_timeline_name, arm_s, dur_s,
                      sum.total_jobs, sum.safety_misses, sum.high_misses, sum.other_misses,
                      sum.total_overruns, sum.degrade_cnt, sum.recover_cnt, sum.safe_entries,
                      sum.mean_loss_pct, sum.ramp_detect_ms, sum.interf_detect_ms);

    for (int i = 0; i < NUM_TASKS; i++) {
        free(g_task_buf[i]);
        g_task_buf[i] = NULL;
    }
    free(g_canary_buf);
    g_canary_buf = NULL;
}

int qcrit_stop_requested(void)
{
    return atomic_load_explicit(&g_stop, memory_order_relaxed);
}

void qcrit_request_stop(void)
{
    atomic_store_explicit(&g_stop, 1, memory_order_release);
}

int qcrit_selftest(void)
{
    int fails = 0;
    fails += rta_selftest();
    fails += governor_selftest();
    fails += hw_selftest();
    return fails;
}

void qcrit_inject_work(int task, int64_t extra_ns)
{
    if (task < 0 || task >= g_ntasks) return;
    if (task == 0 && extra_ns > 0 &&
        atomic_load_explicit(&g_ev_work_ns, memory_order_relaxed) == 0) {
        atomic_store_explicit(&g_ev_work_ns, hw_now_ns(), memory_order_relaxed);
    }
    atomic_store_explicit(&g_inject_ns[task], extra_ns, memory_order_relaxed);
}

void qcrit_inject_interference(int kappa_event_milli)
{
    if (kappa_event_milli > 0 &&
        atomic_load_explicit(&g_ev_interf_ns, memory_order_relaxed) == 0) {
        atomic_store_explicit(&g_ev_interf_ns, hw_now_ns(), memory_order_relaxed);
    }
    atomic_store_explicit(&g_kappa_event_milli, kappa_event_milli, memory_order_relaxed);
}

void qcrit_inject_runaway(int task)
{
    if (task < 0 || task >= g_ntasks) return;
    atomic_store_explicit(&g_runaway[task], 1, memory_order_release);
}

void qcrit_inject_gov_stall(int ms)
{
    if (ms <= 0) {
        atomic_store_explicit(&g_gov_stall_until_ns, 0, memory_order_relaxed);
        return;
    }
    atomic_store_explicit(&g_gov_stall_until_ns, hw_now_ns() + (int64_t)ms * NS_PER_MS,
                          memory_order_relaxed);
}

void qcrit_clear_injections(void)
{
    for (int i = 0; i < NUM_TASKS; i++) {
        atomic_store_explicit(&g_inject_ns[i], 0, memory_order_relaxed);
        atomic_store_explicit(&g_runaway[i], 0, memory_order_relaxed);
    }
    atomic_store_explicit(&g_kappa_event_milli, 0, memory_order_relaxed);
    atomic_store_explicit(&g_gov_stall_until_ns, 0, memory_order_relaxed);
}
