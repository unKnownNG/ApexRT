#include "governor.h"
#include "types.h"
#include "ring.h"
#include "rta.h"
#include "hardware.h"
#include "logger.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_WIN_CAP 128

typedef struct {
    int64_t end_ns;
    int64_t exec_ns;
} CpuSample;

static pthread_t g_gov_tid;
static int g_gov_started = 0;

static pthread_mutex_t g_snap_mtx = PTHREAD_MUTEX_INITIALIZER;
static qcrit_snapshot_t g_snap;

static DetState g_det[NUM_TASKS];
static int32_t g_win[NUM_TASKS][WIN_JOBS];
static int g_win_head[NUM_TASKS];
static int g_win_cnt[NUM_TASKS];
static int32_t g_elev_milli[NUM_TASKS];

static int64_t g_canary_hist[CANARY_HIST];
static int g_can_head = 0;
static int g_can_cnt = 0;
static double g_can_cal_sum = 0.0;
static double g_can_cal_sumsq = 0.0;
static int g_can_cal_n = 0;

static CpuSample g_cpu_hist[MAX_CORES][CPU_WIN_CAP];
static int g_cpu_head[MAX_CORES];

static Config g_cur_cfg;
static int g_calibrating = 1;
static int g_state = GOV_CALIBRATING;
static int g_cause = CAUSE_NONE;
static int32_t g_kappa_est_milli = KAPPA_STATIC_MILLI;
static int32_t g_kappa_milli = KAPPA_STATIC_MILLI;
static int32_t g_last_canary_ratio = 1000;
static int64_t g_last_mode_change_ns = 0;
static int64_t g_last_alarm_ns = 0;

static int64_t g_last_exec_ns[NUM_TASKS];
static int64_t g_last_resp_ns[NUM_TASKS];
static int64_t g_jobs_cnt[NUM_TASKS];
static int64_t g_misses_cnt[NUM_TASKS];
static int64_t g_overruns_cnt[NUM_TASKS];
static double  g_last_stat[NUM_TASKS];

static RtaResult g_last_rta;
static GovSummary g_sum;
static double g_loss_pct_acc = 0.0;
static int g_loss_pct_samples = 0;
static int g_prev_state = GOV_CALIBRATING;

static int det_cusum(DetState *d, double r, double h)
{
    double z;
    if (d->blank > 0) {
        d->blank--;
        return d->alarm;
    }
    z = (r - d->mu) / d->sigma;
    if (z > Z_CLAMP) z = Z_CLAMP;
    if (z < -Z_CLAMP) z = -Z_CLAMP;
    d->g = d->g + z - CUSUM_K;
    if (d->g < 0.0) d->g = 0.0;
    if (d->g > 2.0 * h) d->g = 2.0 * h;
    d->alarm = (d->g > h);
    return d->alarm;
}

static int det_ewma(DetState *d, double r)
{
    double thr;
    if (d->blank > 0) {
        d->blank--;
        return d->alarm;
    }
    d->z_ewma = EWMA_LAMBDA * r + (1.0 - EWMA_LAMBDA) * d->z_ewma;
    thr = d->mu + EWMA_L * d->sigma * sqrt(EWMA_LAMBDA / (2.0 - EWMA_LAMBDA));
    d->alarm = (d->z_ewma > thr);
    return d->alarm;
}

static int cmp_i32(const void *a, const void *b)
{
    int32_t x = *(const int32_t *)a;
    int32_t y = *(const int32_t *)b;
    return (x > y) - (x < y);
}

static int cmp_i64(const void *a, const void *b)
{
    int64_t x = *(const int64_t *)a;
    int64_t y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

static int32_t gov_second_max(const int32_t *win, int cnt)
{
    if (cnt <= 0) return 1000;
    int32_t tmp[WIN_JOBS];
    for (int i = 0; i < cnt; i++) tmp[i] = win[i];
    qsort(tmp, (size_t)cnt, sizeof(int32_t), cmp_i32);
    return (cnt >= 2) ? tmp[cnt - 2] : tmp[cnt - 1];
}

static int64_t gov_median_canary(void)
{
    if (g_can_cnt <= 0) return g_canary_baseline_ns;
    int64_t tmp[CANARY_HIST];
    for (int i = 0; i < g_can_cnt; i++) tmp[i] = g_canary_hist[i];
    qsort(tmp, (size_t)g_can_cnt, sizeof(int64_t), cmp_i64);
    return tmp[g_can_cnt / 2];
}

static void gov_finalize_calibration(void)
{
    for (int i = 0; i < g_ntasks; i++) {
        DetState *d = &g_det[i];
        if (d->ncal > 1) {
            d->mu = d->sum / (double)d->ncal;
            double var = (d->sumsq / (double)d->ncal) - (d->mu * d->mu);
            if (var < 0.0) var = 0.0;
            d->sigma = sqrt(var);
        } else {
            d->mu = 1.0;
            d->sigma = SIGMA_FLOOR;
        }
        if (d->sigma < SIGMA_FLOOR) d->sigma = SIGMA_FLOOR;
        if (d->sigma > SIGMA_CAP) d->sigma = SIGMA_CAP;
        d->g = 0.0;
        d->z_ewma = d->mu;
        d->alarm = 0;
        d->blank = 0;
    }

    if (g_can_cal_n >= 5) {
        double mean = g_can_cal_sum / (double)g_can_cal_n;
        double var = (g_can_cal_sumsq / (double)g_can_cal_n) - (mean * mean);
        if (var < 0.0) var = 0.0;
        if (sqrt(var) > 0.10) {
            g_canary_noisy = 1;
            qcrit_log_event("GOV", "Canary ratio std > 0.10; interference trigger disabled");
        }
    }

    g_calibrating = 0;
    g_state = GOV_NOMINAL;
    g_prev_state = GOV_NOMINAL;
    qcrit_log_event("GOV", "Calibration complete -> NOMINAL");
}

static void read_effective_config(Config *eff)
{
    for (int i = 0; i < g_ntasks; i++) {
        int cmd = atomic_load_explicit(&g_cmd_mode[i], memory_order_acquire);
        int ovr = atomic_load_explicit(&g_ovr_mode[i], memory_order_acquire);
        eff->mode[i] = (ovr > cmd) ? ovr : cmd;
    }
}

static void gov_update_kappa(int64_t now, const Config *eff_cfg, int *out_interf_active)
{
    int64_t med_ns = gov_median_canary();
    int32_t ratio_milli = 1000;
    if (g_canary_baseline_ns > 0 && med_ns > 0) {
        ratio_milli = (int32_t)((1000LL * med_ns) / g_canary_baseline_ns);
    }
    g_last_canary_ratio = ratio_milli;

    int M0 = rta_m_other(eff_cfg, 0);
    int32_t expected = 1000 + KAPPA_STATIC_MILLI * M0;
    int interf_active = (!g_canary_noisy) && (M0 >= 3) &&
                        (ratio_milli > expected + CANARY_DEADBAND_MILLI);

    if (interf_active && (now - g_last_mode_change_ns >= (int64_t)KAPPA_HOLD_MS * NS_PER_MS)) {
        g_kappa_est_milli = (ratio_milli - 1000) / M0;
    } else if (!interf_active) {
        g_kappa_est_milli = KAPPA_STATIC_MILLI;
    }

    int32_t k = (g_kappa_est_milli > KAPPA_STATIC_MILLI) ? g_kappa_est_milli : KAPPA_STATIC_MILLI;
    if (k > KAPPA_MAX_MILLI) k = KAPPA_MAX_MILLI;
    g_kappa_milli = k;

    int any_alarm = 0;
    for (int i = 0; i < g_ntasks; i++) {
        if (g_det[i].alarm) { any_alarm = 1; break; }
    }
    if (interf_active) {
        g_cause = any_alarm ? CAUSE_BOTH : CAUSE_INTERFERENCE;
    } else {
        g_cause = any_alarm ? CAUSE_WORKLOAD : CAUSE_NONE;
    }
    *out_interf_active = interf_active;
}

static void gov_update_elev(int interf_active)
{
    for (int i = 0; i < g_ntasks; i++) {
        if (interf_active) {
            g_elev_milli[i] = 1000;
            continue;
        }
        int32_t sm = gov_second_max(g_win[i], g_win_cnt[i]);
        if (g_det[i].alarm && sm > ELEV_TRIGGER_MILLI) {
            int32_t e = (int32_t)(((int64_t)sm * ELEV_GUARD_MILLI) / 1000LL);
            if (e > ELEV_MAX_MILLI) e = ELEV_MAX_MILLI;
            if (e < 1000) e = 1000;
            g_elev_milli[i] = e;
        } else if (sm <= ELEV_CLEAN_MILLI) {
            g_elev_milli[i] = 1000;
        }
    }
}

static const char *state_str(int st)
{
    switch (st) {
        case GOV_CALIBRATING: return "CALIB";
        case GOV_NOMINAL:     return "NOMINAL";
        case GOV_DEGRADED:    return "DEGRADED";
        case GOV_SAFE_STATE:  return "SAFE";
        default:              return "UNK";
    }
}

static const char *cause_str(int c)
{
    switch (c) {
        case CAUSE_NONE:         return "NONE";
        case CAUSE_WORKLOAD:     return "WORKLOAD";
        case CAUSE_INTERFERENCE: return "INTERFERENCE";
        case CAUSE_BOTH:         return "BOTH";
        default:                 return "UNK";
    }
}

static void format_modes(const Config *cfg, char *buf, size_t sz)
{
    int pos = 0;
    for (int i = 0; i < g_ntasks && pos + 1 < (int)sz; i++) {
        buf[pos++] = (char)('0' + cfg->mode[i]);
    }
    buf[pos] = '\0';
}

static void gov_apply_target(const Config *target, int status, int64_t now)
{
    int changed = 0;
    int degraded_step = 0;
    int recovered_step = 0;

    for (int i = 0; i < g_ntasks; i++) {
        if (target->mode[i] > g_cur_cfg.mode[i]) {
            g_cur_cfg.mode[i] = target->mode[i];
            g_det[i].blank = BLANK_JOBS;
            g_det[i].alarm = 0;
            changed = 1;
            degraded_step = 1;
        }
    }

    if (changed) {
        g_last_mode_change_ns = now;
        if (degraded_step) g_sum.degrade_cnt++;
    } else if (status != SOLVE_SAFE && !atomic_load_explicit(&g_safe_latched, memory_order_acquire)) {
        int any_alarm = 0;
        for (int i = 0; i < g_ntasks; i++) {
            if (g_det[i].alarm) { any_alarm = 1; break; }
        }
        if (!any_alarm &&
            (now - g_last_alarm_ns >= (int64_t)ALARM_QUIET_MS * NS_PER_MS) &&
            (now - g_last_mode_change_ns >= (int64_t)RESTORE_DWELL_MS * NS_PER_MS)) {
            for (int tier = TIER_HIGH; tier >= TIER_BG; tier--) {
                int picked = -1;
                for (int i = 0; i < g_ntasks; i++) {
                    if (g_spec[i].tier != tier) continue;
                    if (target->mode[i] >= g_cur_cfg.mode[i]) continue;
                    int p = g_spec[i].dep;
                    if (p >= 0 && p < g_ntasks && (g_cur_cfg.mode[i] - 1) < g_cur_cfg.mode[p]) continue;
                    picked = i;
                    break;
                }
                if (picked >= 0) {
                    g_cur_cfg.mode[picked]--;
                    g_det[picked].blank = BLANK_JOBS;
                    g_last_mode_change_ns = now;
                    changed = 1;
                    recovered_step = 1;
                    g_sum.recover_cnt++;
                    break;
                }
            }
        }
    }

    for (int i = 0; i < g_ntasks; i++) {
        atomic_store_explicit(&g_cmd_mode[i], g_cur_cfg.mode[i], memory_order_release);
        int fb = 0;
        int dep = g_spec[i].dep;
        if (g_spec[i].tier == TIER_SAFETY && dep >= 0 && dep < g_ntasks && g_cur_cfg.mode[dep] > MODE_FULL) {
            fb = 1;
        }
        atomic_store_explicit(&g_fallback[i], fb, memory_order_release);
    }

    if (changed) {
        int loss_pct = (100 * cfg_loss(&g_cur_cfg)) / cfg_loss_max();
        char mstr[16];
        format_modes(&g_cur_cfg, mstr, sizeof(mstr));

        char alarm_list[32] = "";
        int ap = 0;
        for (int i = 0; i < g_ntasks && ap < 24; i++) {
            if (g_det[i].alarm) {
                ap += snprintf(alarm_list + ap, sizeof(alarm_list) - (size_t)ap, "T%d ", i);
            }
        }
        if (ap == 0) snprintf(alarm_list, sizeof(alarm_list), "-");

        char reason[96];
        snprintf(reason, sizeof(reason), "%s cause=%.12s k=%d al=%.24s",
                 (status == SOLVE_SAFE) ? "SAFE" : (recovered_step ? "RECOVER" : "DEGRADE"),
                 cause_str(g_cause), g_kappa_milli, alarm_list);

        int64_t t_ms = (g_epoch_ns > 0) ? (now - g_epoch_ns) / NS_PER_MS : 0;
        if (t_ms < 0) t_ms = 0;

        int next_st = (status == SOLVE_SAFE) ? GOV_SAFE_STATE : GOV_NOMINAL;
        if (next_st != GOV_SAFE_STATE) {
            for (int i = 0; i < g_ntasks; i++) {
                if (g_cur_cfg.mode[i] > MODE_FULL) { next_st = GOV_DEGRADED; break; }
            }
        }
        char row[192];
        snprintf(row, sizeof(row), "%lld,%s,%s,%d,%d,%d,%s,%.80s",
                 (long long)t_ms,
                 state_str(next_st),
                 cause_str(g_cause), g_kappa_milli, g_last_canary_ratio,
                 loss_pct, mstr, reason);
        log_row(LOG_FILE_DECISIONS, row);

        if (g_sum.interf_detect_ms < 0) {
            int64_t ev_i = atomic_load_explicit(&g_ev_interf_ns, memory_order_relaxed);
            if (ev_i > 0 && now >= ev_i) {
                g_sum.interf_detect_ms = (int)((now - ev_i) / NS_PER_MS);
            }
        }

        char ev[96];
        snprintf(ev, sizeof(ev), "modes=%.12s (%.64s)", mstr, reason);
        qcrit_log_event("GOV", ev);
    }
}

static void gov_build_snapshot(int64_t now, int led_r, int led_y, int led_g, int loss_pct)
{
    int64_t t_ms = (g_epoch_ns > 0) ? (now - g_epoch_ns) / NS_PER_MS : 0;
    if (t_ms < 0) t_ms = 0;

    int32_t util[MAX_CORES];
    int64_t win_ns = 500LL * NS_PER_MS;
    for (int c = 0; c < MAX_CORES; c++) {
        int64_t sum_exec = 0;
        for (int k = 0; k < CPU_WIN_CAP; k++) {
            if (g_cpu_hist[c][k].end_ns > 0 && (now - g_cpu_hist[c][k].end_ns) <= win_ns) {
                sum_exec += g_cpu_hist[c][k].exec_ns;
            }
        }
        int32_t pct = (int32_t)((100LL * sum_exec) / win_ns);
        if (pct > 100) pct = 100;
        util[c] = pct;
    }

    pthread_mutex_lock(&g_snap_mtx);
    g_snap.t_ms = t_ms;
    g_snap.state = g_state;
    g_snap.cause = g_cause;
    g_snap.gov_stalled = atomic_load_explicit(&g_gov_stalled, memory_order_acquire);
    g_snap.safe_latched = atomic_load_explicit(&g_safe_latched, memory_order_acquire);
    g_snap.calibrating = g_calibrating;
    g_snap.kappa_milli = g_kappa_milli;
    g_snap.canary_ratio_milli = g_last_canary_ratio;
    g_snap.loss_pct = loss_pct;
    for (int c = 0; c < MAX_CORES; c++) g_snap.core_util_pct[c] = util[c];
    g_snap.ntasks = g_ntasks;
    for (int i = 0; i < g_ntasks; i++) {
        int cmd = atomic_load_explicit(&g_cmd_mode[i], memory_order_acquire);
        int ovr = atomic_load_explicit(&g_ovr_mode[i], memory_order_acquire);
        g_snap.task[i].mode = (ovr > cmd) ? ovr : cmd;
        g_snap.task[i].fallback = atomic_load_explicit(&g_fallback[i], memory_order_relaxed);
        g_snap.task[i].alarm = g_det[i].alarm;
        g_snap.task[i].exec_ns = g_last_exec_ns[i];
        g_snap.task[i].resp_ns = g_last_resp_ns[i];
        g_snap.task[i].cert_slack_ns = g_last_rta.slack_ns[i];
        g_snap.task[i].jobs = g_jobs_cnt[i];
        g_snap.task[i].misses = g_misses_cnt[i];
        g_snap.task[i].overruns = g_overruns_cnt[i];
    }
    g_snap.led_r = led_r;
    g_snap.led_y = led_y;
    g_snap.led_g = led_g;
    pthread_mutex_unlock(&g_snap_mtx);
}

static void gov_tick(int64_t now)
{
    /* 1. Injected stall */
    if (now < atomic_load_explicit(&g_gov_stall_until_ns, memory_order_relaxed)) {
        return;
    }

    /* 2. Heartbeat */
    atomic_store_explicit(&g_gov_heartbeat_ns, now, memory_order_release);

    /* 3. Drain all 10 task rings + canary ring (<= 64 each) */
    Config eff_cfg;
    read_effective_config(&eff_cfg);

    for (int id = 0; id < g_ntasks; id++) {
        JobRec rec;
        for (int n = 0; n < 64 && ring_pop(&g_rings[id], &rec); n++) {
            int64_t resp_ns = rec.end_ns - rec.release_ns;
            if (resp_ns < 0) resp_ns = 0;
            g_jobs_cnt[id]++;
            g_misses_cnt[id] += rec.miss + rec.skipped;
            g_overruns_cnt[id] += rec.overrun;
            g_last_exec_ns[id] = rec.exec_ns;
            g_last_resp_ns[id] = resp_ns;

            g_sum.total_jobs++;
            g_sum.total_overruns += rec.overrun;
            if (g_spec[id].tier == TIER_SAFETY) {
                g_sum.safety_misses += rec.miss + rec.skipped;
            } else if (g_spec[id].tier == TIER_HIGH) {
                g_sum.high_misses += rec.miss + rec.skipped;
            } else {
                g_sum.other_misses += rec.miss + rec.skipped;
            }

            if (rec.exec_ns > 0) {
                int c = g_spec[id].core;
                if (c >= 0 && c < MAX_CORES) {
                    int pos = g_cpu_head[c];
                    g_cpu_hist[c][pos].end_ns = rec.end_ns;
                    g_cpu_hist[c][pos].exec_ns = rec.exec_ns;
                    g_cpu_head[c] = (pos + 1) % CPU_WIN_CAP;
                }
            }

            double r_norm = 1.0;
            if (!rec.skipped && rec.mode != MODE_SUSPENDED) {
                int64_t design_ns = (g_spec[id].base_ns * g_spec[id].mode[rec.mode].budget_scale_milli) / 1000LL;
                int64_t f_model = 1000LL + (int64_t)g_kappa_milli * (int64_t)rta_m_other(&eff_cfg, g_spec[id].core);
                double denom = (double)design_ns * ((double)f_model / 1000.0);
                double r = (denom > 0.0) ? ((double)rec.exec_ns / denom) : 1.0;
                r_norm = r;
                int32_t r_milli = (int32_t)llround(r * 1000.0);

                if (g_calibrating) {
                    g_det[id].sum += r;
                    g_det[id].sumsq += r * r;
                    g_det[id].ncal++;
                } else {
                    int prev_al = g_det[id].alarm;
                    int al = (g_arm == ARM_EWMA) ? det_ewma(&g_det[id], r)
                                                 : det_cusum(&g_det[id], r, g_cusum_h);
                    g_last_stat[id] = (g_arm == ARM_EWMA) ? g_det[id].z_ewma : g_det[id].g;
                    if (al) {
                        g_last_alarm_ns = now;
                        if (!prev_al) {
                            char amsg[64];
                            snprintf(amsg, sizeof(amsg), "task %d alarm", id);
                            qcrit_log_event((g_arm == ARM_EWMA) ? "EWMA" : "CUSUM", amsg);
                        }
                        if (id == 0 && g_sum.ramp_detect_ms < 0) {
                            int64_t ev_w = atomic_load_explicit(&g_ev_work_ns, memory_order_relaxed);
                            if (ev_w > 0 && rec.end_ns >= ev_w) {
                                g_sum.ramp_detect_ms = (int)((rec.end_ns - ev_w) / NS_PER_MS);
                            }
                        }
                    }
                }

                g_win[id][g_win_head[id]] = r_milli;
                g_win_head[id] = (g_win_head[id] + 1) % WIN_JOBS;
                if (g_win_cnt[id] < WIN_JOBS) g_win_cnt[id]++;
            }

            int64_t t_ms = (g_epoch_ns > 0) ? (rec.end_ns - g_epoch_ns) / NS_PER_MS : 0;
            if (t_ms < 0) t_ms = 0;
            char row[192];
            snprintf(row, sizeof(row),
                     "%lld,%d,%s,%d,%d,%u,%d,%.3f,%.3f,%.3f,%.2f,%d,%d,%d,%d",
                     (long long)t_ms, id, g_spec[id].name, g_spec[id].tier, g_spec[id].core,
                     rec.seq, rec.mode,
                     (double)rec.exec_ns / 1e6, (double)resp_ns / 1e6,
                     r_norm, g_last_stat[id], g_det[id].alarm,
                     rec.miss + rec.skipped, rec.overrun, rec.fallback);
            log_row(LOG_FILE_JOBS, row);
        }
    }

    JobRec crec;
    for (int n = 0; n < 64 && ring_pop(&g_rings[CANARY_ID], &crec); n++) {
        g_canary_hist[g_can_head] = crec.exec_ns;
        g_can_head = (g_can_head + 1) % CANARY_HIST;
        if (g_can_cnt < CANARY_HIST) g_can_cnt++;

        if (g_calibrating && g_canary_baseline_ns > 0) {
            double cr = (double)crec.exec_ns / (double)g_canary_baseline_ns;
            g_can_cal_sum += cr;
            g_can_cal_sumsq += cr * cr;
            g_can_cal_n++;
        }
    }

    /* 4-5. Calibration gate */
    if (g_calibrating) {
        if (now >= g_epoch_ns && (now - g_epoch_ns) >= (int64_t)CALIB_MS * NS_PER_MS) {
            gov_finalize_calibration();
        }
        if (g_calibrating) {
            hw_led_set(0, 1, 0);
            gov_build_snapshot(now, 0, 1, 0, 0);
            return;
        }
    }

    /* 6-7. Canary kappa & demand elevation */
    int interf_active = 0;
    gov_update_kappa(now, &eff_cfg, &interf_active);
    gov_update_elev(interf_active);

    /* 8-10. RTA + solver + apply_target (Arm native skips 9-10) */
    RtaInputs inputs;
    inputs.kappa_milli = g_kappa_milli;
    for (int i = 0; i < NUM_TASKS; i++) inputs.elev_milli[i] = g_elev_milli[i];

    int status = SOLVE_OK;
    if (g_arm != ARM_NATIVE) {
        Config target;
        if (atomic_load_explicit(&g_safe_latched, memory_order_acquire)) {
            for (int i = 0; i < g_ntasks; i++) {
                target.mode[i] = (g_spec[i].tier == TIER_SAFETY) ? MODE_FULL : MODE_SUSPENDED;
            }
            status = SOLVE_SAFE;
        } else {
            status = solve_config(&inputs, &target);
        }
        gov_apply_target(&target, status, now);
    }

    /* 11. State, LED, loss, cert slack */
    rta_check(&g_cur_cfg, &inputs, &g_last_rta);

    int any_deg = 0;
    int any_safety_neg = 0;
    for (int i = 0; i < g_ntasks; i++) {
        if (g_cur_cfg.mode[i] > MODE_FULL) any_deg = 1;
        if (g_spec[i].tier == TIER_SAFETY && g_last_rta.slack_ns[i] < 0) any_safety_neg = 1;
    }

    if (status == SOLVE_SAFE) {
        g_state = GOV_SAFE_STATE;
    } else if (any_deg) {
        g_state = GOV_DEGRADED;
    } else {
        g_state = GOV_NOMINAL;
    }

    if (g_state == GOV_SAFE_STATE && g_prev_state != GOV_SAFE_STATE) {
        g_sum.safe_entries++;
    }
    g_prev_state = g_state;

    int gov_stalled = atomic_load_explicit(&g_gov_stalled, memory_order_acquire);
    int led_r = (g_state == GOV_SAFE_STATE || gov_stalled || any_safety_neg) ? 1 : 0;
    int led_y = (!led_r && g_state == GOV_DEGRADED) ? 1 : 0;
    int led_g = (!led_r && !led_y) ? 1 : 0;
    hw_led_set(led_r, led_y, led_g);

    int loss_pct = (100 * cfg_loss(&g_cur_cfg)) / cfg_loss_max();
    g_loss_pct_acc += (double)loss_pct;
    g_loss_pct_samples++;
    if (loss_pct > g_sum.max_loss_pct) g_sum.max_loss_pct = loss_pct;

    /* 12. Publish snapshot */
    gov_build_snapshot(now, led_r, led_y, led_g, loss_pct);
}

static void *governor_thread(void *arg)
{
    (void)arg;
    if (hw_bind_self(g_mgmt_core) != 0) {
        qcrit_log_event("GOV", "Warning: failed to bind governor core");
    }
    (void)hw_set_fifo(50);

    int64_t next = hw_now_ns() + (int64_t)GOV_TICK_MS * NS_PER_MS;
    while (!atomic_load_explicit(&g_stop, memory_order_relaxed)) {
        hw_sleep_until_ns(next);
        int64_t now = hw_now_ns();
        gov_tick(now);
        next += (int64_t)GOV_TICK_MS * NS_PER_MS;
    }
    return NULL;
}

void gov_reset_state(void)
{
    memset(&g_snap, 0, sizeof(g_snap));
    memset(g_det, 0, sizeof(g_det));
    memset(g_win, 0, sizeof(g_win));
    memset(g_win_head, 0, sizeof(g_win_head));
    memset(g_win_cnt, 0, sizeof(g_win_cnt));
    memset(g_canary_hist, 0, sizeof(g_canary_hist));
    memset(g_cpu_hist, 0, sizeof(g_cpu_hist));
    memset(g_cpu_head, 0, sizeof(g_cpu_head));
    memset(g_last_exec_ns, 0, sizeof(g_last_exec_ns));
    memset(g_last_resp_ns, 0, sizeof(g_last_resp_ns));
    memset(g_jobs_cnt, 0, sizeof(g_jobs_cnt));
    memset(g_misses_cnt, 0, sizeof(g_misses_cnt));
    memset(g_overruns_cnt, 0, sizeof(g_overruns_cnt));
    memset(g_last_stat, 0, sizeof(g_last_stat));
    memset(&g_last_rta, 0, sizeof(g_last_rta));
    memset(&g_sum, 0, sizeof(g_sum));
    g_sum.ramp_detect_ms = -1;
    g_sum.interf_detect_ms = -1;

    for (int i = 0; i < NUM_TASKS; i++) {
        g_cur_cfg.mode[i] = MODE_FULL;
        g_elev_milli[i] = 1000;
        g_det[i].mu = 1.0;
        g_det[i].sigma = SIGMA_FLOOR;
    }

    g_can_head = 0;
    g_can_cnt = 0;
    g_can_cal_sum = 0.0;
    g_can_cal_sumsq = 0.0;
    g_can_cal_n = 0;
    g_calibrating = 1;
    g_state = GOV_CALIBRATING;
    g_prev_state = GOV_CALIBRATING;
    g_cause = CAUSE_NONE;
    g_kappa_est_milli = KAPPA_STATIC_MILLI;
    g_kappa_milli = KAPPA_STATIC_MILLI;
    g_last_canary_ratio = 1000;
    g_last_mode_change_ns = 0;
    g_last_alarm_ns = 0;
    g_loss_pct_acc = 0.0;
    g_loss_pct_samples = 0;
}

int governor_start(void)
{
    if (pthread_create(&g_gov_tid, NULL, governor_thread, NULL) != 0) {
        return -1;
    }
    g_gov_started = 1;
    return 0;
}

void governor_stop(void)
{
    if (g_gov_started) {
        pthread_join(g_gov_tid, NULL);
        g_gov_started = 0;
    }
}

int qcrit_get_snapshot(qcrit_snapshot_t *out)
{
    if (!out) return -1;
    pthread_mutex_lock(&g_snap_mtx);
    *out = g_snap;
    pthread_mutex_unlock(&g_snap_mtx);
    return 0;
}

void gov_get_summary(GovSummary *out)
{
    if (!out) return;
    *out = g_sum;
    out->mean_loss_pct = (g_loss_pct_samples > 0) ? (g_loss_pct_acc / (double)g_loss_pct_samples) : 0.0;
}

int governor_selftest(void)
{
    int fails = 0;
    DetState d;
    memset(&d, 0, sizeof(d));
    d.mu = 1.0;
    d.sigma = 0.05;
    d.z_ewma = 1.0;

    /* D1: 200 samples of r=1.0 never alarm */
    int d1_ok = 1;
    for (int k = 0; k < 200; k++) {
        if (det_cusum(&d, 1.0, 5.0)) { d1_ok = 0; break; }
    }
    if (!d1_ok) { printf("[FAIL] D1 null alarm\n"); fails++; }
    else        { printf("[PASS] D1 200 null samples quiet\n"); }

    /* D2: r=1.5 alarms on the 2nd sample (G=3.5, then 7.0) */
    int a1 = det_cusum(&d, 1.5, 5.0);
    double g1 = d.g;
    int a2 = det_cusum(&d, 1.5, 5.0);
    double g2 = d.g;
    if (a1 != 0 || fabs(g1 - 3.5) > 1e-6 || a2 != 1 || fabs(g2 - 7.0) > 1e-6) {
        printf("[FAIL] D2 step alarm (a1=%d g1=%.2f a2=%d g2=%.2f)\n", a1, g1, a2, g2);
        fails++;
    } else {
        printf("[PASS] D2 step alarms on 2nd sample (G=%.1f -> %.1f)\n", g1, g2);
    }

    /* D3: saturate to cap 10.0, then r=1.0 clears on exactly the 10th sample */
    (void)det_cusum(&d, 1.5, 5.0); /* G hits cap 2*5.0 = 10.0 */
    int cleared_at = -1;
    for (int s = 1; s <= 15; s++) {
        if (!det_cusum(&d, 1.0, 5.0)) {
            cleared_at = s;
            break;
        }
    }
    if (cleared_at != 10) {
        printf("[FAIL] D3 clear timing (cleared_at=%d, expected 10)\n", cleared_at);
        fails++;
    } else {
        printf("[PASS] D3 clears on 10th sample from cap 10.0\n");
    }

    return fails;
}
