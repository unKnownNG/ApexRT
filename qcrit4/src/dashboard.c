#include "dashboard.h"
#include "scenarios.h"
#include "qcrit.h"

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static pthread_t g_ui_tid;
static int g_ui_started = 0;
static int g_ui_arm = ARM_GOVERNOR;
static int g_ui_render = 1;
static struct termios g_orig_termios;
static int g_raw_on = 0;

static void term_raw_on(void)
{
    if (!isatty(STDIN_FILENO) || g_raw_on) return;
    if (tcgetattr(STDIN_FILENO, &g_orig_termios) == -1) return;
    struct termios raw = g_orig_termios;
    raw.c_lflag &= ~(unsigned)(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSAFLUSH, &raw) == 0) {
        g_raw_on = 1;
        const char *hide = "\033[?25l\033[2J";
        (void)write(STDOUT_FILENO, hide, strlen(hide));
    }
}

void dash_term_restore(void)
{
    if (!g_raw_on) return;
    tcsetattr(STDIN_FILENO, TCSAFLUSH, &g_orig_termios);
    g_raw_on = 0;
    const char *show = "\033[?25h\033[0m\n";
    (void)write(STDOUT_FILENO, show, strlen(show));
}

static const char *mode_name(int m)
{
    switch (m) {
        case MODE_FULL:      return "FULL";
        case MODE_REDUCED:   return "REDUCED";
        case MODE_MINIMAL:   return "MINIMAL";
        case MODE_SUSPENDED: return "SUSPEND";
        default:             return "UNKNOWN";
    }
}

static const char *mode_col(int m)
{
    switch (m) {
        case MODE_FULL:      return "\033[92m";
        case MODE_REDUCED:   return "\033[93m";
        case MODE_MINIMAL:   return "\033[33m";
        case MODE_SUSPENDED: return "\033[91m";
        default:             return "\033[0m";
    }
}

static const char *tier_name(int t)
{
    switch (t) {
        case TIER_SAFETY: return "SAFETY";
        case TIER_HIGH:   return "HIGH";
        case TIER_LOW:    return "LOW";
        default:          return "BG";
    }
}

static const char *tier_col(int t)
{
    switch (t) {
        case TIER_SAFETY: return "\033[1;96m";
        case TIER_HIGH:   return "\033[94m";
        case TIER_LOW:    return "\033[95m";
        default:          return "\033[90m";
    }
}

static const char *state_name(int st)
{
    switch (st) {
        case GOV_CALIBRATING: return "CALIB";
        case GOV_NOMINAL:     return "NOMINAL";
        case GOV_DEGRADED:    return "DEGRADED";
        case GOV_SAFE_STATE:  return "SAFE_STATE";
        default:              return "UNKNOWN";
    }
}

static const char *cause_name(int c)
{
    switch (c) {
        case CAUSE_NONE:         return "none";
        case CAUSE_WORKLOAD:     return "workload";
        case CAUSE_INTERFERENCE: return "interference";
        case CAUSE_BOTH:         return "both";
        default:                 return "?";
    }
}

static void fmt_ms5(double ms, char *out, size_t sz)
{
    if (ms < 0.0) ms = 0.0;
    if (ms < 99.95) {
        snprintf(out, sz, "%5.1f", ms);
    } else if (ms < 999.5) {
        snprintf(out, sz, "%5.1f", ms);
    } else {
        snprintf(out, sz, "%5.0f", ms);
    }
}

static void fmt_slack6(double ms, char *out, size_t sz)
{
    if (ms > -99.9 && ms < 99.9) {
        snprintf(out, sz, "%+6.1f", ms);
    } else {
        snprintf(out, sz, "%+6.0f", ms);
    }
}

static void fmt_load_bar(int64_t resp_ns, int64_t dl_ns, int mode, int has_jobs,
                         char *out, size_t sz)
{
    if (mode == MODE_SUSPENDED || !has_jobs || dl_ns <= 0) {
        snprintf(out, sz, "\033[90m[------]\033[0m");
        return;
    }
    double ratio = (double)resp_ns / (double)dl_ns;
    if (ratio < 0.0) ratio = 0.0;
    if (ratio > 1.0) ratio = 1.0;
    int filled = (int)(ratio * 6.0 + 0.5);
    if (filled > 6) filled = 6;

    char bars[7];
    for (int i = 0; i < 6; i++) bars[i] = (i < filled) ? '#' : '-';
    bars[6] = '\0';

    const char *col = "\033[92m";
    if (ratio >= 0.80) col = "\033[1;91m";
    else if (ratio >= 0.50) col = "\033[93m";
    snprintf(out, sz, "%s[%s]\033[0m", col, bars);
}

static void fmt_core_bar(int32_t pct, char *out, size_t sz)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    int filled = (pct * 8 + 50) / 100;
    if (filled > 8) filled = 8;
    char bars[9];
    for (int i = 0; i < 8; i++) bars[i] = (i < filled) ? '#' : '.';
    bars[8] = '\0';

    const char *col = "\033[92m";
    if (pct >= 80) col = "\033[91m";
    else if (pct >= 55) col = "\033[93m";
    snprintf(out, sz, "%s[%s]\033[0m%3d%%", col, bars, pct);
}

static const char *event_col(const char *ev)
{
    if (strstr(ev, "[ENF]") || strstr(ev, "[CUSUM]") || strstr(ev, "[EWMA]")) {
        return "\033[91m";
    }
    if (strstr(ev, "[SCN]")) return "\033[96m";
    if (strstr(ev, "[KEY]")) return "\033[95m";
    if (strstr(ev, "[GOV]")) return "\033[93m";
    return "\033[37m";
}

static void dash_render(const qcrit_snapshot_t *s, char events[][96], int nev)
{
    char buf[8192];
    int p = 0;
    const int cap = (int)sizeof(buf);

    const char *arm_s = (g_ui_arm == ARM_NATIVE) ? "native" :
                        (g_ui_arm == ARM_EWMA)   ? "ewma" : "governor";
    const char *scn_title = (strcmp(scn_name(), "f1") == 0) ? "F1 ECU" : "ROAD ADAS";

    const char *st_pill = "\033[1;42;30m NOMINAL  \033[0m";
    if (s->state == GOV_CALIBRATING) st_pill = "\033[1;46;30m  CALIB   \033[0m";
    else if (s->state == GOV_DEGRADED) st_pill = "\033[1;43;30m DEGRADED \033[0m";
    else if (s->state == GOV_SAFE_STATE) st_pill = "\033[1;41;97m   SAFE   \033[0m";

    const char *led_s = s->led_r ? "\033[1;41;97m[R]\033[0m\033[90m[ ][ ]\033[0m" :
                        s->led_y ? "\033[90m[ ]\033[0m\033[1;43;30m[Y]\033[0m\033[90m[ ]\033[0m" :
                                   "\033[90m[ ][ ]\033[0m\033[1;42;30m[G]\033[0m";

    const char *cause_str_h = "NONE (NOMINAL)";
    const char *cause_col = "\033[92m";
    if (s->cause == CAUSE_WORKLOAD) {
        cause_str_h = "WORKLOAD SURGE";
        cause_col = "\033[93m";
    } else if (s->cause == CAUSE_INTERFERENCE) {
        cause_str_h = "MEM CONTENTION";
        cause_col = "\033[95m";
    } else if (s->cause == CAUSE_BOTH) {
        cause_str_h = "SURGE + MEM";
        cause_col = "\033[1;91m";
    }

    const char *div = "-------------------------------------------------------------------------------";

    p += snprintf(buf + p, (size_t)(cap - p),
                  "\033[H"
                  "\033[1;46;30m QCRIT \033[44;97m %-9s | %-8s | t=%5.1fs \033[0m %s LED %s\033[K\n"
                  "Cause: %s%-14s\033[0m | Canary: %4.2fx | QoS Loss: %3d%% | Latch: %s%s\033[0m\033[K\n"
                  "\033[90m%s\033[0m\033[K\n"
                  "\033[1m%-2s %-14s %-6s %-2s %-7s %5s %5s %6s %-8s %-5s %3s\033[0m\033[K\n"
                  "\033[90m%s\033[0m\033[K\n",
                  scn_title, arm_s, (double)s->t_ms / 1000.0, st_pill, led_s,
                  cause_col, cause_str_h,
                  (double)s->canary_ratio_milli / 1000.0,
                  s->loss_pct,
                  s->safe_latched ? "\033[1;91mYES" : "\033[92mno ",
                  scn_is_paused() ? " [PAU]" : "",
                  div,
                  "ID", "Task", "Tier", "C", "Mode", "Exec", "Resp", "Slack", "Load", "State", "Mis",
                  div);

    int64_t safety_misses = 0;
    int any_fallback = 0;
    for (int i = 0; i < s->ntasks && p < cap - 320; i++) {
        int tier = scn_task_tier(i);
        if (tier == TIER_SAFETY) safety_misses += s->task[i].misses;
        if (s->task[i].fallback) any_fallback = 1;

        int64_t dl = scn_task_deadline_ns(i);
        int has_jobs = (s->task[i].jobs > 0);
        double obs_slack_ms = has_jobs ? (double)(dl - s->task[i].resp_ns) / 1e6 : (double)dl / 1e6;

        char exec_s[16], resp_s[16], slk_s[16], bar_s[48];
        fmt_ms5((double)s->task[i].exec_ns / 1e6, exec_s, sizeof(exec_s));
        fmt_ms5((double)s->task[i].resp_ns / 1e6, resp_s, sizeof(resp_s));
        fmt_slack6(obs_slack_ms, slk_s, sizeof(slk_s));
        fmt_load_bar(s->task[i].resp_ns, dl, s->task[i].mode, has_jobs, bar_s, sizeof(bar_s));

        const char *slk_col = (s->task[i].mode == MODE_SUSPENDED) ? "\033[90m" :
                              (obs_slack_ms < 0.0) ? "\033[1;91m" : "\033[32m";

        const char *st_col = "\033[92m";
        const char *st_txt = "OK";
        if (s->task[i].mode == MODE_SUSPENDED) {
            st_col = "\033[91m";
            st_txt = "SUSP";
        } else if (s->task[i].alarm) {
            st_col = "\033[1;91m";
            st_txt = "ALARM";
        } else if (s->task[i].fallback) {
            st_col = "\033[1;96m";
            st_txt = "FBACK";
        } else if (s->task[i].mode > MODE_FULL) {
            st_col = "\033[93m";
            st_txt = "DEG";
        }

        p += snprintf(buf + p, (size_t)(cap - p),
                      "%2d %-14.14s %s%-6s\033[0m C%1d %s%-7s\033[0m %s %s %s%s\033[0m %s %s%-5s\033[0m %3lld\033[K\n",
                      i, scn_task_name(i),
                      tier_col(tier), tier_name(tier),
                      scn_task_core(i),
                      mode_col(s->task[i].mode), mode_name(s->task[i].mode),
                      exec_s, resp_s,
                      slk_col, slk_s,
                      bar_s,
                      st_col, st_txt,
                      (long long)s->task[i].misses);
    }

    char b0[48], b1[48], b2[48];
    fmt_core_bar(s->core_util_pct[0], b0, sizeof(b0));
    fmt_core_bar(s->core_util_pct[1], b1, sizeof(b1));
    fmt_core_bar(s->core_util_pct[2], b2, sizeof(b2));

    p += snprintf(buf + p, (size_t)(cap - p),
                  "\033[90m%s\033[0m\033[K\n"
                  "Cores: C0 %s  C1 %s  C2 %s | Gov: %s\033[0m\033[K\n"
                  "\033[1mSAFETY:\033[0m Misses: %s%lld\033[0m | Fallback: %s | Mode: %s\033[0m\033[K\n"
                  "\033[1mRecent Events:\033[0m\033[K\n",
                  div,
                  b0, b1, b2,
                  s->gov_stalled ? "\033[1;91mSTALLED" : "\033[92mOK",
                  (safety_misses == 0) ? "\033[1;92m" : "\033[1;91m", (long long)safety_misses,
                  any_fallback ? "\033[1;96mACTIVE \033[0m" : "\033[90mSTANDBY\033[0m",
                  scn_is_auto() ? "\033[92mAUTO" : "\033[93mMANUAL");

    for (int i = 0; i < nev && i < 3 && p < cap - 160; i++) {
        p += snprintf(buf + p, (size_t)(cap - p), " %s%.76s\033[0m\033[K\n",
                      event_col(events[i]), events[i]);
    }
    for (int i = nev; i < 3 && p < cap - 160; i++) {
        p += snprintf(buf + p, (size_t)(cap - p), "\033[K\n");
    }

    p += snprintf(buf + p, (size_t)(cap - p),
                  "\033[90mKeys: 1:Work 2:Ramp 3:Mem 4:Run 5:Stall 6:Ovld 7:Dep a:Auto r:Rply c:Clr q:Quit\033[0m\033[K\033[J");

    if (p > 0) {
        (void)write(STDOUT_FILENO, buf, (size_t)p);
    }
}

static void sleep_abs_100ms(struct timespec *next)
{
    next->tv_nsec += 100000000L;
    if (next->tv_nsec >= 1000000000L) {
        next->tv_sec += 1;
        next->tv_nsec -= 1000000000L;
    }
    int rc;
    do {
        rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL);
    } while (rc == EINTR);
}

static void *ui_thread(void *arg)
{
    (void)arg;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 15;
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    int last_sec = -1;

    while (!qcrit_stop_requested()) {
        sleep_abs_100ms(&next);
        if (qcrit_stop_requested()) break;

        if (g_ui_render && g_raw_on) {
            unsigned char ch = 0;
            while (read(STDIN_FILENO, &ch, 1) == 1) {
                scn_key((int)ch);
            }
        }

        qcrit_snapshot_t snap;
        memset(&snap, 0, sizeof(snap));
        (void)qcrit_get_snapshot(&snap);
        scn_tick(snap.t_ms);

        if (g_ui_render) {
            char events[3][96];
            int nev = qcrit_get_events(events, 3);
            dash_render(&snap, events, nev);
        } else {
            int sec = (int)(snap.t_ms / 1000LL);
            if (sec > last_sec) {
                last_sec = sec;
                printf("[%3ds] state=%s cause=%s kappa=%.3f loss=%d%% t0_miss=%lld t0_exec=%.2fms\n",
                       sec, state_name(snap.state), cause_name(snap.cause),
                       (double)snap.kappa_milli / 1000.0, snap.loss_pct,
                       (long long)snap.task[0].misses, (double)snap.task[0].exec_ns / 1e6);
                fflush(stdout);
            }
        }
    }
    return NULL;
}

int dash_start(int arm, int render)
{
    g_ui_arm = arm;
    g_ui_render = render;
    if (g_ui_render) {
        term_raw_on();
        atexit(dash_term_restore);
    }
    if (pthread_create(&g_ui_tid, NULL, ui_thread, NULL) != 0) {
        dash_term_restore();
        return -1;
    }
    g_ui_started = 1;
    return 0;
}

void dash_stop(void)
{
    if (g_ui_started) {
        pthread_join(g_ui_tid, NULL);
        g_ui_started = 0;
    }
    dash_term_restore();
}
