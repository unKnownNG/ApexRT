#include "logger.h"
#include "types.h"
#include "hardware.h"

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#define LOG_SLOT_CAP 4096
#define LOG_LINE_MAX 192
#define EVENT_RING_CAP 32

typedef struct {
    int file;
    char line[LOG_LINE_MAX];
} LogSlot;

static pthread_t g_log_tid;
static int g_log_started = 0;
static char g_dir[128] = "/tmp/qcrit3";
static FILE *g_fp[3] = { NULL, NULL, NULL };

static pthread_mutex_t g_log_mtx = PTHREAD_MUTEX_INITIALIZER;
static LogSlot g_log_buf[LOG_SLOT_CAP];
static int g_log_head = 0;
static int g_log_tail = 0;
static int g_log_cnt = 0;
static uint32_t g_log_drops = 0;

static pthread_mutex_t g_ev_mtx = PTHREAD_MUTEX_INITIALIZER;
static char g_ev_lines[EVENT_RING_CAP][96];
static int g_ev_head = 0;
static int g_ev_cnt = 0;

static int mkdir_p(const char *path)
{
    char tmp[160];
    snprintf(tmp, sizeof(tmp), "%s", path);
    size_t len = strlen(tmp);
    if (len == 0) return -1;
    if (tmp[len - 1] == '/') tmp[len - 1] = '\0';

    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/') {
            *p = '\0';
            if (mkdir(tmp, 0755) != 0 && errno != EEXIST) return -1;
            *p = '/';
        }
    }
    if (mkdir(tmp, 0755) != 0 && errno != EEXIST) return -1;
    return 0;
}

static void drain_log_ring(void)
{
    LogSlot batch[64];
    for (;;) {
        int n = 0;
        pthread_mutex_lock(&g_log_mtx);
        while (n < 64 && g_log_cnt > 0) {
            batch[n++] = g_log_buf[g_log_tail];
            g_log_tail = (g_log_tail + 1) % LOG_SLOT_CAP;
            g_log_cnt--;
        }
        pthread_mutex_unlock(&g_log_mtx);

        if (n == 0) break;
        for (int i = 0; i < n; i++) {
            int f = batch[i].file;
            if (f >= 0 && f < 3 && g_fp[f] != NULL) {
                fprintf(g_fp[f], "%s\n", batch[i].line);
            }
        }
    }
    for (int f = 0; f < 3; f++) {
        if (g_fp[f]) fflush(g_fp[f]);
    }
}

static void *logger_thread(void *arg)
{
    (void)arg;
    if (hw_bind_self(g_mgmt_core) != 0) {
        qcrit_log_event("LOG", "Warning: failed to bind logger core");
    }
    (void)hw_set_fifo(10);

    int64_t next = hw_now_ns() + (int64_t)LOGGER_FLUSH_MS * NS_PER_MS;
    while (!atomic_load_explicit(&g_stop, memory_order_relaxed)) {
        hw_sleep_until_ns(next);
        drain_log_ring();
        next += (int64_t)LOGGER_FLUSH_MS * NS_PER_MS;
    }
    drain_log_ring();
    return NULL;
}

int logger_start(const char *dir)
{
    if (dir && dir[0]) {
        snprintf(g_dir, sizeof(g_dir), "%s", dir);
    }
    if (mkdir_p(g_dir) != 0) {
        return -1;
    }

    char p0[160], p1[160], p2[160];
    snprintf(p0, sizeof(p0), "%s/jobs.csv", g_dir);
    snprintf(p1, sizeof(p1), "%s/decisions.csv", g_dir);
    snprintf(p2, sizeof(p2), "%s/events.csv", g_dir);

    g_fp[0] = fopen(p0, "w");
    g_fp[1] = fopen(p1, "w");
    g_fp[2] = fopen(p2, "w");
    if (!g_fp[0] || !g_fp[1] || !g_fp[2]) {
        for (int i = 0; i < 3; i++) {
            if (g_fp[i]) { fclose(g_fp[i]); g_fp[i] = NULL; }
        }
        return -1;
    }

    fprintf(g_fp[0], "ts_ms,task_id,name,tier,core,seq,mode,exec_ms,resp_ms,r_norm,det_stat,alarm,miss,overrun,fallback\n");
    fprintf(g_fp[1], "ts_ms,state,cause,kappa_milli,canary_ratio_milli,loss_pct,modes,reason\n");
    fprintf(g_fp[2], "ts_ms,src,msg\n");
    for (int i = 0; i < 3; i++) fflush(g_fp[i]);

    pthread_mutex_lock(&g_log_mtx);
    g_log_head = 0;
    g_log_tail = 0;
    g_log_cnt = 0;
    g_log_drops = 0;
    pthread_mutex_unlock(&g_log_mtx);

    if (pthread_create(&g_log_tid, NULL, logger_thread, NULL) != 0) {
        for (int i = 0; i < 3; i++) {
            fclose(g_fp[i]);
            g_fp[i] = NULL;
        }
        return -1;
    }
    g_log_started = 1;
    return 0;
}

void log_row(int file, const char *line)
{
    if (!line) return;
    pthread_mutex_lock(&g_log_mtx);
    if (g_log_cnt >= LOG_SLOT_CAP) {
        g_log_drops++;
        pthread_mutex_unlock(&g_log_mtx);
        return;
    }
    g_log_buf[g_log_head].file = file;
    snprintf(g_log_buf[g_log_head].line, LOG_LINE_MAX, "%s", line);
    g_log_head = (g_log_head + 1) % LOG_SLOT_CAP;
    g_log_cnt++;
    pthread_mutex_unlock(&g_log_mtx);
}

void log_stop(void)
{
    if (g_log_started) {
        pthread_join(g_log_tid, NULL);
        g_log_started = 0;
    }
    drain_log_ring();
    for (int i = 0; i < 3; i++) {
        if (g_fp[i]) {
            fclose(g_fp[i]);
            g_fp[i] = NULL;
        }
    }
}

uint32_t log_get_dropped(void)
{
    pthread_mutex_lock(&g_log_mtx);
    uint32_t d = g_log_drops;
    pthread_mutex_unlock(&g_log_mtx);
    return d;
}

void qcrit_log_event(const char *src, const char *msg)
{
    int64_t now = hw_now_ns();
    int64_t t_ms = (g_epoch_ns > 0) ? (now - g_epoch_ns) / NS_PER_MS : 0;
    if (t_ms < 0) t_ms = 0;

    char clean_msg[80];
    snprintf(clean_msg, sizeof(clean_msg), "%s", msg ? msg : "");
    for (int i = 0; clean_msg[i]; i++) {
        if (clean_msg[i] == ',') clean_msg[i] = ';';
    }

    char formatted[96];
    snprintf(formatted, sizeof(formatted), "[%5.1f] [%s] %.72s",
             (double)t_ms / 1000.0, src ? src : "SYS", clean_msg);

    pthread_mutex_lock(&g_ev_mtx);
    snprintf(g_ev_lines[g_ev_head], 96, "%s", formatted);
    g_ev_head = (g_ev_head + 1) % EVENT_RING_CAP;
    if (g_ev_cnt < EVENT_RING_CAP) g_ev_cnt++;
    pthread_mutex_unlock(&g_ev_mtx);

    char csv_line[LOG_LINE_MAX];
    snprintf(csv_line, sizeof(csv_line), "%lld,%s,%s",
             (long long)t_ms, src ? src : "SYS", clean_msg);
    log_row(LOG_FILE_EVENTS, csv_line);
}

int qcrit_get_events(char lines[][96], int max)
{
    if (!lines || max <= 0) return 0;
    pthread_mutex_lock(&g_ev_mtx);
    int n = (g_ev_cnt < max) ? g_ev_cnt : max;
    int start = (g_ev_head - n + EVENT_RING_CAP) % EVENT_RING_CAP;
    for (int i = 0; i < n; i++) {
        int idx = (start + i) % EVENT_RING_CAP;
        snprintf(lines[i], 96, "%s", g_ev_lines[idx]);
    }
    pthread_mutex_unlock(&g_ev_mtx);
    return n;
}

void log_write_summary(const char *scenario, const char *timeline, const char *arm,
                       double duration_s, int total_jobs, int safety_misses,
                       int high_misses, int other_misses, int total_overruns,
                       int degrade_steps, int restore_steps, int safe_entries,
                       double mean_loss_pct, int ramp_detect_ms,
                       int interf_detect_ms)
{
    char path[160];
    snprintf(path, sizeof(path), "%s/summary.csv", g_dir);

    int need_hdr = 0;
    FILE *chk = fopen(path, "r");
    if (!chk) {
        need_hdr = 1;
    } else {
        fseek(chk, 0, SEEK_END);
        if (ftell(chk) <= 0) need_hdr = 1;
        fclose(chk);
    }

    FILE *fp = fopen(path, "a");
    if (!fp) return;
    if (need_hdr) {
        fprintf(fp, "scenario,timeline,arm,duration_s,cores,jobs_total,safety_misses,high_misses,other_misses,overruns,degrade_steps,restore_steps,safe_entries,mean_loss_pct,ramp_detect_ms,interf_detect_ms,log_drops,vm_caveat\n");
    }
    fprintf(fp, "%s,%s,%s,%.2f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%d,%d,%u,emulated-interference-VM\n",
            scenario ? scenario : "f1",
            timeline ? timeline : "rain",
            arm ? arm : "governor",
            duration_s,
            g_ncpu,
            total_jobs,
            safety_misses,
            high_misses,
            other_misses,
            total_overruns,
            degrade_steps,
            restore_steps,
            safe_entries,
            mean_loss_pct,
            ramp_detect_ms,
            interf_detect_ms,
            log_get_dropped());
    fclose(fp);
}
