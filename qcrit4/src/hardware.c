#include "hardware.h"
#include "types.h"
#include "ring.h"

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(__QNX__) || defined(__QNXNTO__)
#include <sys/neutrino.h>
#include <sys/syspage.h>
#endif

static volatile uint64_t g_sink = 0;
static double g_compute_iters_per_ns = 0.5;
static double g_mem_steps_per_ns = 0.05;
static _Atomic int g_cputime_fallback = 0;
static _Atomic int g_led_r = 0;
static _Atomic int g_led_y = 0;
static _Atomic int g_led_g = 1;

static struct timespec ns_to_timespec(int64_t ns)
{
    struct timespec ts;
    if (ns < 0) ns = 0;
    ts.tv_sec = (time_t)(ns / 1000000000LL);
    ts.tv_nsec = (long)(ns % 1000000000LL);
    return ts;
}

static int64_t timespec_to_ns(const struct timespec *ts)
{
    return (int64_t)ts->tv_sec * 1000000000LL + (int64_t)ts->tv_nsec;
}

int64_t hw_now_ns(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return timespec_to_ns(&ts);
}

int hw_num_cpus(void)
{
#if defined(__QNX__) || defined(__QNXNTO__)
    int n = (int)_syspage_ptr->num_cpu;
    if (n < 1) n = 1;
    if (n > MAX_CORES) n = MAX_CORES;
    return n;
#else
    return MAX_CORES;
#endif
}

int hw_bind_self(int core)
{
#if defined(__QNX__) || defined(__QNXNTO__)
    unsigned ncpu = _syspage_ptr->num_cpu;
    if (core < 0 || (unsigned)core >= ncpu) {
        return -1;
    }
    unsigned rsize = (unsigned)RMSK_SIZE(ncpu);
    if (rsize == 0U || rsize > 16U) {
        return -1;
    }
    struct {
        int size;
        unsigned masks[32];
    } rm;
    memset(&rm, 0, sizeof(rm));
    rm.size = (int)rsize;
    RMSK_SET((unsigned)core, &rm.masks[0]);
    RMSK_SET((unsigned)core, &rm.masks[rsize]);
    if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET_INHERIT, &rm) == -1) {
        return -1;
    }
    return 0;
#else
    (void)core;
    return 0;
#endif
}

int hw_set_fifo(int prio)
{
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    return (rc == 0) ? 0 : -1;
}

int hw_set_sporadic(int prio, int64_t budget_ns, int64_t period_ns)
{
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    if (period_ns <= 1000000LL) period_ns = 1000000LL;
    if (budget_ns >= period_ns) budget_ns = period_ns - 500000LL;
    if (budget_ns < 200000LL) budget_ns = 200000LL;

    sp.sched_priority = prio;
    sp.sched_ss_low_priority = SPOR_LOW_PRIO;
    sp.sched_ss_max_repl = SPOR_MAX_REPL;
    sp.sched_ss_repl_period = ns_to_timespec(period_ns);
    sp.sched_ss_init_budget = ns_to_timespec(budget_ns);

    int rc = pthread_setschedparam(pthread_self(), SCHED_SPORADIC, &sp);
    return (rc == 0) ? 0 : -1;
}

int64_t hw_cpu_time_ns(void)
{
    if (atomic_load_explicit(&g_cputime_fallback, memory_order_relaxed)) {
        return hw_now_ns();
    }
    struct timespec ts;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) != 0) {
        return hw_now_ns();
    }
    return timespec_to_ns(&ts);
}

void hw_sleep_until_ns(int64_t t)
{
    struct timespec req = ns_to_timespec(t);
    int rc;
    do {
        rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &req, NULL);
    } while (rc == EINTR);
}

static void run_compute_iters(uint64_t iters)
{
    uint64_t x = g_sink ^ 0x9E3779B97F4A7C15ULL;
    for (uint64_t i = 0; i < iters; i++) {
        x = x * 6364136223846793005ULL + 1442695040888963407ULL;
        x ^= (x >> 17);
    }
    g_sink = x;
}

static void run_memory_steps(uint64_t steps, uint8_t *buf, size_t bytes)
{
    if (!buf || bytes < 64U) {
        run_compute_iters(steps * 4ULL);
        return;
    }
    uint64_t lcg = g_sink ^ 0xA0761D6478BD642FULL;
    size_t mask_lines = bytes / 64U;
    uint64_t acc = 0;
    for (uint64_t i = 0; i < steps; i++) {
        lcg = lcg * 2862933555777941757ULL + 3037000493ULL;
        size_t idx = (size_t)((lcg >> 16) % mask_lines) * 64U;
        uint8_t v = (uint8_t)(buf[idx] + 1U);
        buf[idx] = v;
        acc += v;
    }
    g_sink ^= acc;
}

void hw_calibrate(void)
{
    uint64_t iters = 2000000ULL;
    for (int attempt = 0; attempt < 4; attempt++) {
        int64_t t0 = hw_now_ns();
        run_compute_iters(iters);
        int64_t dt = hw_now_ns() - t0;
        if (dt >= 15LL * NS_PER_MS) {
            g_compute_iters_per_ns = (double)iters / (double)dt;
            break;
        }
        if (dt > 0) {
            double scale = (double)(25LL * NS_PER_MS) / (double)dt;
            iters = (uint64_t)((double)iters * scale);
        } else {
            iters *= 4ULL;
        }
    }

    uint8_t *cal_buf = (uint8_t *)malloc(MEM_SWEEP_BYTES);
    if (cal_buf) {
        for (size_t off = 0; off < MEM_SWEEP_BYTES; off += 4096U) {
            cal_buf[off] = (uint8_t)(off & 0xFFU);
        }
        uint64_t steps = 200000ULL;
        for (int attempt = 0; attempt < 4; attempt++) {
            int64_t t0 = hw_now_ns();
            run_memory_steps(steps, cal_buf, MEM_SWEEP_BYTES);
            int64_t dt = hw_now_ns() - t0;
            if (dt >= 15LL * NS_PER_MS) {
                g_mem_steps_per_ns = (double)steps / (double)dt;
                break;
            }
            if (dt > 0) {
                double scale = (double)(25LL * NS_PER_MS) / (double)dt;
                steps = (uint64_t)((double)steps * scale);
            } else {
                steps *= 4ULL;
            }
        }
        free(cal_buf);
    }
}

void hw_burn(int type, int64_t ns, uint8_t *buf, size_t bytes,
             const _Atomic int32_t *abort_epoch, int32_t epoch0)
{
    if (ns <= 0) return;

    int64_t rem = ns;
    while (rem > 0) {
        int64_t chunk = (rem > BURN_CHUNK_NS) ? BURN_CHUNK_NS : rem;
        if (type == WORK_MEMORY && buf != NULL && bytes >= 64U) {
            uint64_t steps = (uint64_t)((double)chunk * g_mem_steps_per_ns);
            if (steps < 1ULL) steps = 1ULL;
            run_memory_steps(steps, buf, bytes);
        } else {
            uint64_t iters = (uint64_t)((double)chunk * g_compute_iters_per_ns);
            if (iters < 1ULL) iters = 1ULL;
            run_compute_iters(iters);
        }
        rem -= chunk;

        if (abort_epoch != NULL &&
            atomic_load_explicit(abort_epoch, memory_order_relaxed) != epoch0) {
            return;
        }
    }
}

void hw_led_set(int r, int y, int g)
{
    /* #if 0 -- future hardware GPIO backend stub -- #endif */
    atomic_store_explicit(&g_led_r, r ? 1 : 0, memory_order_relaxed);
    atomic_store_explicit(&g_led_y, y ? 1 : 0, memory_order_relaxed);
    atomic_store_explicit(&g_led_g, g ? 1 : 0, memory_order_relaxed);
}

void hw_led_get(int *r, int *y, int *g)
{
    if (r) *r = atomic_load_explicit(&g_led_r, memory_order_relaxed);
    if (y) *y = atomic_load_explicit(&g_led_y, memory_order_relaxed);
    if (g) *g = atomic_load_explicit(&g_led_g, memory_order_relaxed);
}

static int cmp_i64(const void *a, const void *b)
{
    int64_t x = *(const int64_t *)a;
    int64_t y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

void hw_noise_floor(int period_ms, int secs)
{
    if (period_ms <= 0) period_ms = 10;
    if (secs <= 0) secs = 2;
    int count = (secs * 1000) / period_ms;
    if (count > 2000) count = 2000;
    int64_t *jit = (int64_t *)calloc((size_t)count, sizeof(int64_t));
    if (!jit) return;

    int64_t period_ns = (int64_t)period_ms * NS_PER_MS;
    int64_t next = hw_now_ns() + period_ns;
    int64_t sum = 0;

    for (int i = 0; i < count; i++) {
        hw_sleep_until_ns(next);
        int64_t wake = hw_now_ns();
        int64_t delta = wake - next;
        if (delta < 0) delta = 0;
        jit[i] = delta;
        sum += delta;
        next += period_ns;
    }

    qsort(jit, (size_t)count, sizeof(int64_t), cmp_i64);
    int p99_idx = (count * 99) / 100;
    if (p99_idx >= count) p99_idx = count - 1;
    printf("[NOISE] %d samples @ %dms: min=%lld us, mean=%lld us, p99=%lld us, max=%lld us\n",
           count, period_ms,
           (long long)(jit[0] / 1000LL),
           (long long)((sum / count) / 1000LL),
           (long long)(jit[p99_idx] / 1000LL),
           (long long)(jit[count - 1] / 1000LL));
    free(jit);
}

int hw_selftest(void)
{
    int fails = 0;
    hw_calibrate();

    /* 1. Burn accuracy (20 ms within 10%) */
    int64_t w0 = hw_now_ns();
    hw_burn(WORK_COMPUTE, 20LL * NS_PER_MS, NULL, 0, NULL, 0);
    int64_t w1 = hw_now_ns();
    double burn_ms = (double)(w1 - w0) / 1e6;
    if (burn_ms < 18.0 || burn_ms > 22.0) {
        printf("[FAIL] hw burn 20ms accuracy: got %.2f ms\n", burn_ms);
        fails++;
    } else {
        printf("[PASS] hw burn 20ms accuracy: %.2f ms\n", burn_ms);
    }

    /* 2. CPU-time check (V6) */
    int64_t wall0 = hw_now_ns();
    int64_t cpu0 = hw_cpu_time_ns();
    hw_burn(WORK_COMPUTE, 20LL * NS_PER_MS, NULL, 0, NULL, 0);
    int64_t cpu1 = hw_cpu_time_ns();
    int64_t wall1 = hw_now_ns();
    int64_t dwall = wall1 - wall0;
    int64_t dcpu = cpu1 - cpu0;
    if (dcpu <= 0 || dcpu * 2 < dwall) {
        atomic_store_explicit(&g_cputime_fallback, 1, memory_order_relaxed);
        printf("[WARN] CLOCK_THREAD_CPUTIME_ID delta low (%lld vs %lld ns); fallback enabled\n",
               (long long)dcpu, (long long)dwall);
    } else {
        printf("[PASS] hw cputime check: cpu=%.2f ms vs wall=%.2f ms\n",
               (double)dcpu / 1e6, (double)dwall / 1e6);
    }

    /* 3. Ring property R1: push 300 without popping -> 256 accepted, 44 dropped; pop 256 in order */
    Ring r;
    ring_init(&r);
    int accepted = 0;
    for (uint32_t seq = 0; seq < 300U; seq++) {
        JobRec in_rec;
        memset(&in_rec, 0, sizeof(in_rec));
        in_rec.seq = seq;
        in_rec.task_id = (int32_t)(seq % 10U);
        if (ring_push(&r, &in_rec)) accepted++;
    }
    uint32_t dropped = atomic_load_explicit(&r.dropped, memory_order_relaxed);
    int popped = 0;
    int order_ok = 1;
    JobRec out_rec;
    while (ring_pop(&r, &out_rec)) {
        if (out_rec.seq != (uint32_t)popped) {
            order_ok = 0;
            break;
        }
        popped++;
    }
    if (accepted != RING_CAP || dropped != 44U || popped != RING_CAP || !order_ok) {
        printf("[FAIL] R1 ring test: acc=%d drop=%u pop=%d order=%d\n",
               accepted, dropped, popped, order_ok);
        fails++;
    } else {
        printf("[PASS] R1 ring test: accepted=%d dropped=%u popped=%d\n",
               accepted, dropped, popped);
    }

    hw_noise_floor(10, 1);
    return fails;
}
