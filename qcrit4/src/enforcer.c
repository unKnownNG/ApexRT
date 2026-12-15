#include "enforcer.h"
#include "types.h"
#include "hardware.h"

#include <pthread.h>
#include <stdio.h>

#define MISS_HIST_CAP 16

static pthread_t g_enf_tid;
static int g_enf_started = 0;

static int64_t g_hold_until[NUM_TASKS];
static int64_t g_latch_until = 0;
static uint32_t g_prev_safety_cnt[NUM_TASKS];
static int64_t g_recent_misses[MISS_HIST_CAP];
static int g_miss_head = 0;
static int g_miss_cnt = 0;
static int g_prev_stalled = 0;
static int g_prev_latched = 0;

static void record_safety_miss(int64_t ts_ns, int64_t now)
{
    g_recent_misses[g_miss_head] = ts_ns;
    g_miss_head = (g_miss_head + 1) % MISS_HIST_CAP;
    if (g_miss_cnt < MISS_HIST_CAP) g_miss_cnt++;

    int win_cnt = 0;
    int64_t win_ns = (int64_t)SAFETY_MISS_WIN_MS * NS_PER_MS;
    for (int i = 0; i < g_miss_cnt; i++) {
        if (ts_ns - g_recent_misses[i] <= win_ns) {
            win_cnt++;
        }
    }
    if (win_cnt >= SAFETY_MISS_COUNT) {
        g_latch_until = now + (int64_t)LATCH_HOLD_MS * NS_PER_MS;
        if (!g_prev_latched) {
            qcrit_log_event("ENF", "Safety misses >= 2 in 1s -> SAFE LATCH 5s");
            g_prev_latched = 1;
        }
    }
}

static void enf_tick(int64_t now)
{
    /* 1. Governor stall check */
    int64_t hb = atomic_load_explicit(&g_gov_heartbeat_ns, memory_order_acquire);
    int stalled_now = (hb > 0 && (now - hb) > (int64_t)GOV_STALL_MS * NS_PER_MS);
    atomic_store_explicit(&g_gov_stalled, stalled_now, memory_order_release);
    if (stalled_now != g_prev_stalled) {
        qcrit_log_event("ENF", stalled_now ? "Governor heartbeat STALLED" : "Governor heartbeat recovered");
        g_prev_stalled = stalled_now;
    }

    /* 2. Non-safety hang & consecutive overrun escalation */
    for (int i = 0; i < g_ntasks; i++) {
        if (g_spec[i].tier == TIER_SAFETY) continue;
        if (now < g_hold_until[i]) continue;

        int cmd = atomic_load_explicit(&g_cmd_mode[i], memory_order_acquire);
        int ovr = atomic_load_explicit(&g_ovr_mode[i], memory_order_acquire);
        int eff = (ovr > cmd) ? ovr : cmd;
        if (eff == MODE_SUSPENDED) continue;

        int64_t last_p = atomic_load_explicit(&g_last_progress_ns[i], memory_order_relaxed);
        int hang = (now > g_epoch_ns && last_p > 0 &&
                    (now - last_p) > (int64_t)STALL_FACTOR * g_spec[i].period_ns +
                                     (int64_t)STALL_EXTRA_MS * NS_PER_MS);
        int overrunner = (atomic_load_explicit(&g_consec_overrun[i], memory_order_relaxed) >= OVERRUN_CONSEC);

        if (hang || overrunner) {
            g_hold_until[i] = now + (int64_t)OVR_HOLD_MS * NS_PER_MS;
            atomic_fetch_add_explicit(&g_abort_epoch[i], 1, memory_order_release);
            char msg[80];
            snprintf(msg, sizeof(msg), "Task %d %s -> suspended 5s",
                     i, hang ? "stalled" : "overrun x3");
            qcrit_log_event("ENF", msg);
        }
    }

    /* 3. Safety miss sliding-window latch */
    for (int i = 0; i < g_ntasks; i++) {
        if (g_spec[i].tier != TIER_SAFETY) continue;
        uint32_t cnt = atomic_load_explicit(&g_safety_miss_cnt[i], memory_order_acquire);
        if (cnt > g_prev_safety_cnt[i]) {
            g_prev_safety_cnt[i] = cnt;
            int64_t mts = atomic_load_explicit(&g_safety_miss_last_ns[i], memory_order_acquire);
            record_safety_miss(mts, now);
        }
    }

    int latched_now = (now < g_latch_until);
    if (!latched_now && g_prev_latched) {
        qcrit_log_event("ENF", "Safe latch hold expired");
        g_prev_latched = 0;
    }
    atomic_store_explicit(&g_safe_latched, latched_now, memory_order_release);

    /* 4. Publish per-task override modes */
    for (int i = 0; i < g_ntasks; i++) {
        if (g_spec[i].tier == TIER_SAFETY) {
            atomic_store_explicit(&g_ovr_mode[i], MODE_FULL, memory_order_release);
        } else {
            int ovr = (now < g_hold_until[i] || latched_now) ? MODE_SUSPENDED : MODE_FULL;
            atomic_store_explicit(&g_ovr_mode[i], ovr, memory_order_release);
        }
    }
}

static void *enforcer_thread(void *arg)
{
    (void)arg;
    if (hw_bind_self(g_mgmt_core) != 0) {
        qcrit_log_event("ENF", "Warning: failed to bind enforcer core");
    }
    (void)hw_set_fifo(60);

    int64_t next = hw_now_ns() + (int64_t)ENF_TICK_MS * NS_PER_MS;
    while (!atomic_load_explicit(&g_stop, memory_order_relaxed)) {
        hw_sleep_until_ns(next);
        int64_t now = hw_now_ns();
        enf_tick(now);
        next += (int64_t)ENF_TICK_MS * NS_PER_MS;
    }
    return NULL;
}

int enforcer_start(void)
{
    for (int i = 0; i < NUM_TASKS; i++) {
        g_hold_until[i] = 0;
        g_prev_safety_cnt[i] = 0;
    }
    g_latch_until = 0;
    g_miss_head = 0;
    g_miss_cnt = 0;
    g_prev_stalled = 0;
    g_prev_latched = 0;

    if (pthread_create(&g_enf_tid, NULL, enforcer_thread, NULL) != 0) {
        return -1;
    }
    g_enf_started = 1;
    return 0;
}

void enforcer_stop(void)
{
    if (g_enf_started) {
        pthread_join(g_enf_tid, NULL);
        g_enf_started = 0;
    }
}
