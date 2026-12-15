#include "rta.h"
#include <stdio.h>
#include <string.h>

static int64_t ceil_div(int64_t a, int64_t b)
{
    if (a <= 0 || b <= 0) return 0;
    return (a + b - 1LL) / b;
}

static int64_t cprime(int i, const Config *cfg, const RtaInputs *in, int64_t f_milli)
{
    int64_t c = g_spec[i].base_ns * g_spec[i].mode[cfg->mode[i]].budget_scale_milli / 1000LL;
    c = c * (int64_t)in->elev_milli[i] / 1000LL;
    return ceil_div(c * f_milli, 1000LL);
}

void rta_init(void)
{
    for (int core = 0; core < MAX_CORES; core++) {
        g_core_n[core] = 0;
        for (int i = 0; i < g_ntasks; i++) {
            if (g_spec[i].core == core) {
                g_core_order[core][g_core_n[core]++] = i;
            }
        }
        /* Sort descending by prio, tie-break lower id */
        for (int a = 1; a < g_core_n[core]; a++) {
            int key = g_core_order[core][a];
            int b = a - 1;
            while (b >= 0) {
                int prev = g_core_order[core][b];
                if (g_spec[prev].prio < g_spec[key].prio ||
                    (g_spec[prev].prio == g_spec[key].prio && prev > key)) {
                    g_core_order[core][b + 1] = prev;
                    b--;
                } else {
                    break;
                }
            }
            g_core_order[core][b + 1] = key;
        }
    }
}

int rta_m_other(const Config *cfg, int core)
{
    int m = 0, j;
    for (j = 0; j < g_ntasks; j++) {
        if (g_spec[j].core == core || cfg->mode[j] == MODE_SUSPENDED) continue;
        m += g_spec[j].mode[cfg->mode[j]].mem_intensity;
    }
    return m;
}

int rta_check(const Config *cfg, const RtaInputs *in, RtaResult *out)
{
    int core, a, b, i, j, it;
    out->n_viol = 0;
    out->safety_viol = 0;
    for (i = 0; i < g_ntasks; i++) {
        out->rj_ns[i] = 0;
        out->slack_ns[i] = 0;
        out->viol[i] = 0;
    }

    for (core = 0; core < g_ncpu; core++) {
        int64_t f = 1000LL + (int64_t)in->kappa_milli * (int64_t)rta_m_other(cfg, core);
        for (a = 0; a < g_core_n[core]; a++) {
            int64_t ci, R, Rn, rj, d, margin;
            i = g_core_order[core][a];
            if (cfg->mode[i] == MODE_SUSPENDED) continue;

            ci = cprime(i, cfg, in, f);
            R = B_NS + ci;
            for (it = 0; it < RTA_MAX_ITER; it++) {
                Rn = B_NS + ci;
                for (b = 0; b < a; b++) {
                    j = g_core_order[core][b];
                    if (cfg->mode[j] == MODE_SUSPENDED) continue;
                    Rn += ceil_div(R + J_NS, g_spec[j].period_ns) * cprime(j, cfg, in, f);
                }
                if (Rn == R) break;
                R = Rn;
                if (R + J_NS > g_spec[i].deadline_ns) break;
            }
            rj = R + J_NS;
            d = g_spec[i].deadline_ns;
            margin = d * (g_spec[i].tier == TIER_SAFETY ? MARGIN_SAFETY_PCT : MARGIN_OTHER_PCT) / 100LL;
            out->rj_ns[i] = rj;
            out->slack_ns[i] = d - rj;
            if (it == RTA_MAX_ITER || d - rj < margin) {
                out->viol[i] = 1;
                out->n_viol++;
                if (g_spec[i].tier == TIER_SAFETY) out->safety_viol++;
            }
        }
    }
    return out->n_viol == 0;
}

static int feasible(const Config *c, const RtaInputs *in)
{
    RtaResult r;
    return rta_check(c, in, &r);
}

void cfg_normalize(Config *c)
{
    int pass, i, p;
    for (pass = 0; pass < NUM_TASKS; pass++) {
        for (i = 0; i < g_ntasks; i++) {
            p = g_spec[i].dep;
            if (p < 0 || p >= g_ntasks || g_spec[i].tier == TIER_SAFETY) continue;
            if (c->mode[i] < c->mode[p]) c->mode[i] = c->mode[p];
        }
    }
}

static int gain(const Config *c, int i)
{
    return g_spec[i].mode[c->mode[i]].loss - g_spec[i].mode[c->mode[i] - 1].loss;
}

static int before(int x, int y, const Config *c)
{
    if (g_spec[x].tier != g_spec[y].tier) return g_spec[x].tier > g_spec[y].tier;
    if (gain(c, x) != gain(c, y)) return gain(c, x) > gain(c, y);
    return x < y;
}

static int relax_one(Config *c, const RtaInputs *in)
{
    int order[NUM_TASKS], n = 0, i, a, b, t, p;
    for (i = 0; i < g_ntasks; i++) {
        if (g_spec[i].tier != TIER_SAFETY && c->mode[i] > MODE_FULL) {
            order[n++] = i;
        }
    }
    for (a = 1; a < n; a++) {
        t = order[a];
        for (b = a - 1; b >= 0 && before(t, order[b], c); b--) {
            order[b + 1] = order[b];
        }
        order[b + 1] = t;
    }
    for (a = 0; a < n; a++) {
        Config trial = *c;
        i = order[a];
        trial.mode[i] = c->mode[i] - 1;
        p = g_spec[i].dep;
        if (p >= 0 && p < g_ntasks && trial.mode[i] < trial.mode[p]) continue;
        if (feasible(&trial, in)) {
            *c = trial;
            return 1;
        }
    }
    return 0;
}

int solve_config(const RtaInputs *in, Config *out)
{
    Config c;
    int k, i;
    for (i = 0; i < g_ntasks; i++) c.mode[i] = MODE_FULL;
    if (feasible(&c, in)) {
        *out = c;
        return SOLVE_OK;
    }
    for (k = TIER_BG; k <= TIER_HIGH; k++) {
        for (i = 0; i < g_ntasks; i++) {
            c.mode[i] = MODE_FULL;
            if (g_spec[i].tier != TIER_SAFETY && g_spec[i].tier <= k) {
                c.mode[i] = g_spec[i].max_mode;
            }
        }
        cfg_normalize(&c);
        if (!feasible(&c, in)) continue;
        while (relax_one(&c, in)) { }
        *out = c;
        return SOLVE_OK;
    }
    for (i = 0; i < g_ntasks; i++) {
        out->mode[i] = (g_spec[i].tier == TIER_SAFETY) ? MODE_FULL : MODE_SUSPENDED;
    }
    return SOLVE_SAFE;
}

int cfg_loss(const Config *c)
{
    int total = 0;
    for (int i = 0; i < g_ntasks; i++) {
        if (g_spec[i].tier == TIER_SAFETY) continue;
        int m = c->mode[i];
        if (g_spec[i].tier == TIER_HIGH && m == MODE_SUSPENDED) {
            total += 1000;
        } else {
            total += g_spec[i].mode[m].loss;
        }
    }
    return total;
}

int cfg_loss_max(void)
{
    int total = 0;
    for (int i = 0; i < g_ntasks; i++) {
        if (g_spec[i].tier == TIER_SAFETY) continue;
        if (g_spec[i].tier == TIER_HIGH) {
            total += 1000;
        } else {
            total += g_spec[i].mode[g_spec[i].max_mode].loss;
        }
    }
    return (total > 0) ? total : 1;
}

static void init_test_task(int id, int tier, int prio, int core,
                           int64_t t_ms, int64_t d_ms, int64_t b_ms,
                           int max_mode, int dep, int m_int, int l_r, int l_m, int l_s)
{
    qcrit_task_spec_t *s = &g_spec[id];
    memset(s, 0, sizeof(*s));
    s->name = "test";
    s->tier = tier;
    s->prio = prio;
    s->core = core;
    s->period_ns = t_ms * NS_PER_MS;
    s->deadline_ns = d_ms * NS_PER_MS;
    s->base_ns = b_ms * NS_PER_MS;
    s->max_mode = max_mode;
    s->dep = dep;
    s->mode[MODE_FULL] = (qcrit_mode_spec_t){ 1000, m_int, 0 };
    s->mode[MODE_REDUCED] = (qcrit_mode_spec_t){ 500, (m_int > 0 ? 1 : 0), l_r };
    s->mode[MODE_MINIMAL] = (qcrit_mode_spec_t){ 250, 0, l_m };
    s->mode[MODE_SUSPENDED] = (qcrit_mode_spec_t){ 0, 0, l_s };
}

static int approx_ms(int64_t ns, double expected_ms)
{
    double got = (double)ns / 1e6;
    double d = got - expected_ms;
    if (d < 0.0) d = -d;
    return d <= 0.02;
}

int rta_selftest(void)
{
    qcrit_task_spec_t saved_spec[NUM_TASKS];
    int saved_ntasks = g_ntasks, saved_ncpu = g_ncpu;
    int saved_order[MAX_CORES][NUM_TASKS], saved_n[MAX_CORES];
    memcpy(saved_spec, g_spec, sizeof(saved_spec));
    memcpy(saved_order, g_core_order, sizeof(saved_order));
    memcpy(saved_n, g_core_n, sizeof(saved_n));

    int fails = 0;
    g_ntasks = 10;
    g_ncpu = 4;
    init_test_task(0, TIER_SAFETY, 63, 0, 20, 12, 2, 0, 4, 0, 0, 0, 0);
    g_spec[0].base_ns = 2500000LL;
    init_test_task(1, TIER_SAFETY, 62, 0, 20, 12, 2, 0, -1, 0, 0, 0, 0);
    g_spec[1].base_ns = 2500000LL;
    init_test_task(2, TIER_HIGH,   45, 0, 40, 15, 4, 2, -1, 1, 200, 500, 1000);
    init_test_task(3, TIER_HIGH,   44, 1, 50, 30, 8, 2, -1, 1, 180, 450, 1000);
    init_test_task(4, TIER_HIGH,   43, 1, 60, 45, 12, 2, -1, 2, 220, 520, 1000);
    init_test_task(5, TIER_LOW,    25, 2, 80, 80, 10, 3, 2, 1, 20, 45, 80);
    init_test_task(6, TIER_LOW,    24, 2, 100, 100, 12, 3, -1, 2, 15, 35, 70);
    init_test_task(7, TIER_LOW,    23, 2, 120, 120, 10, 3, -1, 2, 15, 35, 65);
    init_test_task(8, TIER_BG,     12, 2, 200, 200, 20, 3, -1, 3, 5, 15, 30);
    init_test_task(9, TIER_BG,     11, 2, 200, 200, 20, 3, -1, 3, 5, 12, 25);
    rta_init();

    Config cfg;
    RtaInputs in;
    RtaResult res;
    for (int i = 0; i < NUM_TASKS; i++) {
        cfg.mode[i] = MODE_FULL;
        in.elev_milli[i] = 1000;
    }

    /* K1: kappa 20, all FULL */
    static const double k1_exp[NUM_TASKS] = { 4.40, 7.60, 12.72, 11.12, 26.00, 12.00, 24.96, 35.76, 57.36, 78.96 };
    in.kappa_milli = 20;
    int ok1 = rta_check(&cfg, &in, &res);
    int k1_ok = (ok1 == 1 && res.n_viol == 0);
    for (int i = 0; i < NUM_TASKS; i++) {
        if (!approx_ms(res.rj_ns[i], k1_exp[i])) k1_ok = 0;
    }
    if (!k1_ok) {
        printf("[FAIL] K1 known answers\n");
        fails++;
    } else {
        printf("[PASS] K1 known answers (0 viol, t2=%.2fms, t9=%.2fms)\n",
               (double)res.rj_ns[2] / 1e6, (double)res.rj_ns[9] / 1e6);
    }

    /* K2: kappa 40, all FULL */
    static const double k2_exp[NUM_TASKS] = { 5.10, 9.00, 15.24, 13.04, 30.80, 12.80, 26.72, 38.32, 61.52, 96.32 };
    in.kappa_milli = 40;
    int ok2 = rta_check(&cfg, &in, &res);
    int k2_ok = (ok2 == 0 && res.viol[2] == 1 && res.n_viol == 1);
    for (int i = 0; i < NUM_TASKS; i++) {
        if (!approx_ms(res.rj_ns[i], k2_exp[i])) k2_ok = 0;
    }
    if (!k2_ok) {
        printf("[FAIL] K2 known answers (viol[2]=%d n_viol=%d t9=%.2f)\n",
               res.viol[2], res.n_viol, (double)res.rj_ns[9] / 1e6);
        fails++;
    } else {
        printf("[PASS] K2 known answers (t2=%.2fms viol, t9=%.2fms)\n",
               (double)res.rj_ns[2] / 1e6, (double)res.rj_ns[9] / 1e6);
    }

    /* K3: kappa 20, elev[0]=2070 */
    in.kappa_milli = 20;
    in.elev_milli[0] = 2070;
    int ok3 = rta_check(&cfg, &in, &res);
    int k3_ok = (ok3 == 0 && approx_ms(res.rj_ns[0], 7.82) &&
                 approx_ms(res.rj_ns[1], 11.02) && res.viol[1] == 1 &&
                 approx_ms(res.rj_ns[2], 16.14) && res.viol[2] == 1);
    if (!k3_ok) {
        printf("[FAIL] K3 known answers (t0=%.2f t1=%.2f v1=%d t2=%.2f v2=%d)\n",
               (double)res.rj_ns[0] / 1e6, (double)res.rj_ns[1] / 1e6, res.viol[1],
               (double)res.rj_ns[2] / 1e6, res.viol[2]);
        fails++;
    } else {
        printf("[PASS] K3 known answers (t0=%.2f, t1=%.2f viol, t2=%.2f viol)\n",
               (double)res.rj_ns[0] / 1e6, (double)res.rj_ns[1] / 1e6, (double)res.rj_ns[2] / 1e6);
    }

    /* S1: kappa 20, no elevation -> SOLVE_OK, all FULL */
    in.elev_milli[0] = 1000;
    Config sol;
    int st = solve_config(&in, &sol);
    int s1_ok = (st == SOLVE_OK);
    for (int i = 0; i < NUM_TASKS; i++) if (sol.mode[i] != MODE_FULL) s1_ok = 0;
    if (!s1_ok) { printf("[FAIL] S1\n"); fails++; } else { printf("[PASS] S1 nominal FULL\n"); }

    /* S2: kappa 60, no elevation -> SOLVE_OK, tasks 0..4 FULL, passes rta_check, loss <= all-5..9-SUSP */
    in.kappa_milli = 60;
    st = solve_config(&in, &sol);
    Config ref;
    for (int i = 0; i < NUM_TASKS; i++) ref.mode[i] = (i >= 5) ? MODE_SUSPENDED : MODE_FULL;
    int s2_ok = (st == SOLVE_OK && rta_check(&sol, &in, &res) && cfg_loss(&sol) <= cfg_loss(&ref));
    for (int i = 0; i <= 4; i++) if (sol.mode[i] != MODE_FULL) s2_ok = 0;
    if (!s2_ok) { printf("[FAIL] S2\n"); fails++; } else { printf("[PASS] S2 kappa=60 sheds LOW/BG only\n"); }

    /* S3: kappa 20, elev[0] = 2070 -> SOLVE_OK, tasks 0..4 FULL, passes rta_check, some 5..9 != FULL */
    in.kappa_milli = 20;
    in.elev_milli[0] = 2070;
    st = solve_config(&in, &sol);
    int any_nonfull = 0;
    int s3_ok = (st == SOLVE_OK && rta_check(&sol, &in, &res));
    for (int i = 0; i <= 4; i++) if (sol.mode[i] != MODE_FULL) s3_ok = 0;
    for (int i = 5; i < NUM_TASKS; i++) if (sol.mode[i] != MODE_FULL) any_nonfull = 1;
    if (!s3_ok || !any_nonfull) { printf("[FAIL] S3\n"); fails++; } else { printf("[PASS] S3 elev[0]=2070\n"); }

    /* S4: kappa 20, elev[0] = 3220 -> SOLVE_SAFE */
    in.elev_milli[0] = 3220;
    st = solve_config(&in, &sol);
    int s4_ok = (st == SOLVE_SAFE && sol.mode[0] == MODE_FULL && sol.mode[1] == MODE_FULL);
    for (int i = 2; i < NUM_TASKS; i++) if (sol.mode[i] != MODE_SUSPENDED) s4_ok = 0;
    if (!s4_ok) { printf("[FAIL] S4\n"); fails++; } else { printf("[PASS] S4 elev[0]=3220 SAFE\n"); }

    /* S5: cfg_normalize {task 2 = REDUCED, task 5 = FULL} -> task 5 = REDUCED, task 0 untouched */
    Config norm;
    for (int i = 0; i < NUM_TASKS; i++) norm.mode[i] = MODE_FULL;
    norm.mode[2] = MODE_REDUCED;
    cfg_normalize(&norm);
    if (norm.mode[5] != MODE_REDUCED || norm.mode[0] != MODE_FULL) {
        printf("[FAIL] S5 cfg_normalize\n");
        fails++;
    } else {
        printf("[PASS] S5 cfg_normalize\n");
    }

    memcpy(g_spec, saved_spec, sizeof(saved_spec));
    memcpy(g_core_order, saved_order, sizeof(saved_order));
    memcpy(g_core_n, saved_n, sizeof(saved_n));
    g_ntasks = saved_ntasks;
    g_ncpu = saved_ncpu;
    return fails;
}
