#include "scenarios.h"
#include "qcrit.h"

#include <stdio.h>
#include <string.h>

#define SCN_TIME_SCALE 8
#define SCN_NS_PER_MS  1000000LL
#define SCN_T0_MS      5000LL /* start + CALIB_MS(4000) + 1000 */

static int g_scn_id = 0;
static int g_tl_id = 0; /* 0 = rain, 1 = stress */
static int g_paused = 0;
static int g_auto = 1;
static int g_step_done[8];
static int64_t g_last_t_ms = 0;
static int64_t g_tl_base_ms = SCN_T0_MS;

static int g_ramp_active = 0;
static int g_ramp_task = 0;
static int64_t g_ramp_start_ms = -1;
static int64_t g_ramp_dur_ms = 0;
static int64_t g_ramp_target_ns = 0;

static qcrit_task_spec_t g_scn_specs[QCRIT_MAX_TASKS];
static int g_scn_ntasks = 0;

static void scn_job_default(void *ctx, int mode, int fallback, int64_t work_ns)
{
    (void)ctx;
    (void)mode;
    (void)fallback;
    qcrit_burn(work_ns);
}

static void add_task(const char *name, int tier, int prio, int core,
                     int64_t period_ms, int64_t deadline_ms, int64_t base_us,
                     int max_mode, int dep, int work_type,
                     int m_f, int m_r, int m_m, int l_r, int l_m, int l_s)
{
    qcrit_task_spec_t s;
    memset(&s, 0, sizeof(s));
    s.name = name;
    s.tier = tier;
    s.prio = prio;
    s.core = core;
    s.period_ns = period_ms * SCN_TIME_SCALE * SCN_NS_PER_MS;
    s.deadline_ns = deadline_ms * SCN_TIME_SCALE * SCN_NS_PER_MS;
    s.base_ns = base_us * SCN_TIME_SCALE * 1000LL;
    s.max_mode = max_mode;
    s.dep = dep;
    s.work_type = work_type;

    s.mode[MODE_FULL]      = (qcrit_mode_spec_t){ 1000, m_f, 0 };
    s.mode[MODE_REDUCED]   = (qcrit_mode_spec_t){ 500,  m_r, l_r };
    s.mode[MODE_MINIMAL]   = (qcrit_mode_spec_t){ 250,  m_m, l_m };
    s.mode[MODE_SUSPENDED] = (qcrit_mode_spec_t){ 0,    0,   l_s };
    s.job = scn_job_default;
    s.ctx = NULL;

    int id = qcrit_register_task(&s);
    if (id >= 0 && id < QCRIT_MAX_TASKS) {
        g_scn_specs[id] = s;
        if (id + 1 > g_scn_ntasks) g_scn_ntasks = id + 1;
    }
}

int scn_register(int scenario, int timeline)
{
    g_scn_id = scenario ? 1 : 0;
    g_tl_id = timeline ? 1 : 0;
    g_scn_ntasks = 0;
    g_paused = 0;
    g_auto = 1;
    g_last_t_ms = 0;
    g_tl_base_ms = SCN_T0_MS;
    memset(g_step_done, 0, sizeof(g_step_done));
    g_ramp_active = 0;
    g_ramp_start_ms = -1;

    if (g_scn_id == 0) {
        /* Section 8.1: F1 task table */
        add_task("traction_ctrl",  TIER_SAFETY, 63, 0,  20,  12,  2500, MODE_FULL,      4,  WORK_COMPUTE, 0,0,0,   0,   0,   0);
        add_task("brake_wire",     TIER_SAFETY, 62, 0,  20,  12,  2500, MODE_FULL,     -1,  WORK_COMPUTE, 0,0,0,   0,   0,   0);
        add_task("susp_active",    TIER_HIGH,   45, 0,  40,  15,  4000, MODE_MINIMAL,  -1,  WORK_COMPUTE, 1,1,0, 200, 500,1000);
        add_task("drs_ctrl",       TIER_HIGH,   44, 1,  50,  30,  8000, MODE_MINIMAL,  -1,  WORK_COMPUTE, 1,1,0, 180, 450,1000);
        add_task("tire_monitor",   TIER_HIGH,   43, 1,  60,  45, 12000, MODE_MINIMAL,  -1,  WORK_MEMORY,  2,1,1, 220, 520,1000);
        add_task("driver_display", TIER_LOW,    25, 2,  80,  80, 10000, MODE_SUSPENDED, 2,  WORK_COMPUTE, 1,1,0,  20,  45,  80);
        add_task("race_strategy",  TIER_LOW,    24, 2, 100, 100, 12000, MODE_SUSPENDED,-1,  WORK_MEMORY,  2,1,1,  15,  35,  70);
        add_task("radio_comm",     TIER_LOW,    23, 2, 120, 120, 10000, MODE_SUSPENDED,-1,  WORK_MEMORY,  2,1,1,  15,  35,  65);
        add_task("data_logger",    TIER_BG,     12, 2, 200, 200, 20000, MODE_SUSPENDED,-1,  WORK_MEMORY,  3,2,1,   5,  15,  30);
        add_task("telemetry_up",   TIER_BG,     11, 2, 200, 200, 20000, MODE_SUSPENDED,-1,  WORK_MEMORY,  3,2,1,   5,  12,  25);
    } else {
        /* Section 8.1: ADAS task table (identical numbers and deps) */
        add_task("aeb_ctrl",       TIER_SAFETY, 63, 0,  20,  12,  2500, MODE_FULL,      4,  WORK_COMPUTE, 0,0,0,   0,   0,   0);
        add_task("steer_torque",   TIER_SAFETY, 62, 0,  20,  12,  2500, MODE_FULL,     -1,  WORK_COMPUTE, 0,0,0,   0,   0,   0);
        add_task("lane_keep",      TIER_HIGH,   45, 0,  40,  15,  4000, MODE_MINIMAL,  -1,  WORK_COMPUTE, 1,1,0, 200, 500,1000);
        add_task("acc_planner",    TIER_HIGH,   44, 1,  50,  30,  8000, MODE_MINIMAL,  -1,  WORK_COMPUTE, 1,1,0, 180, 450,1000);
        add_task("lidar_fusion",   TIER_HIGH,   43, 1,  60,  45, 12000, MODE_MINIMAL,  -1,  WORK_MEMORY,  2,1,1, 220, 520,1000);
        add_task("hud_overlay",    TIER_LOW,    25, 2,  80,  80, 10000, MODE_SUSPENDED, 2,  WORK_COMPUTE, 1,1,0,  20,  45,  80);
        add_task("nav_routing",    TIER_LOW,    24, 2, 100, 100, 12000, MODE_SUSPENDED,-1,  WORK_MEMORY,  2,1,1,  15,  35,  70);
        add_task("v2x_comm",       TIER_LOW,    23, 2, 120, 120, 10000, MODE_SUSPENDED,-1,  WORK_MEMORY,  2,1,1,  15,  35,  65);
        add_task("dashcam_rec",    TIER_BG,     12, 2, 200, 200, 20000, MODE_SUSPENDED,-1,  WORK_MEMORY,  3,2,1,   5,  15,  30);
        add_task("cloud_sync",     TIER_BG,     11, 2, 200, 200, 20000, MODE_SUSPENDED,-1,  WORK_MEMORY,  3,2,1,   5,  12,  25);
    }
    return (g_scn_ntasks == QCRIT_MAX_TASKS) ? 0 : -1;
}

static void start_ramp(int task, int64_t target_ns, int64_t dur_ms, int64_t start_ms)
{
    g_ramp_active = 1;
    g_ramp_task = task;
    g_ramp_target_ns = target_ns;
    g_ramp_dur_ms = dur_ms;
    g_ramp_start_ms = start_ms;
}

static void clear_all_local(void)
{
    g_ramp_active = 0;
    g_ramp_start_ms = -1;
    qcrit_clear_injections();
}

void scn_tick(int64_t t_ms)
{
    g_last_t_ms = t_ms;
    if (g_paused) return;

    if (g_ramp_active) {
        if (g_ramp_start_ms < 0) g_ramp_start_ms = t_ms;
        int64_t el = t_ms - g_ramp_start_ms;
        if (el >= g_ramp_dur_ms) {
            qcrit_inject_work(g_ramp_task, g_ramp_target_ns);
            g_ramp_active = 0;
        } else if (el >= 0 && g_ramp_dur_ms > 0) {
            int64_t val = (g_ramp_target_ns * el) / g_ramp_dur_ms;
            if (val < 100000LL) val = 100000LL; /* first tick non-zero for ramp_detect_ms */
            qcrit_inject_work(g_ramp_task, val);
        }
    }

    if (!g_auto || t_ms < g_tl_base_ms) return;
    int64_t dt = t_ms - g_tl_base_ms;

    if (g_tl_id == 0) {
        /* Section 9.1: Timeline rain (60 s) */
        if (!g_step_done[0] && dt >= 8000LL) {
            g_step_done[0] = 1;
            qcrit_inject_interference(40);
            qcrit_log_event("SCN", g_scn_id == 0
                ? "HEAVY RAIN: Memory bus contention (+40)"
                : "SENSOR CLUTTER: Memory bus contention (+40)");
        }
        if (!g_step_done[1] && dt >= 18000LL) {
            g_step_done[1] = 1;
            qcrit_inject_interference(0);
            qcrit_log_event("SCN", "Contention cleared -> hysteresis recovery");
        }
        if (!g_step_done[2] && dt >= 30000LL) {
            g_step_done[2] = 1;
            start_ramp(0, 2000000LL * SCN_TIME_SCALE, 6000LL, t_ms);
            qcrit_log_event("SCN", g_scn_id == 0
                ? "AQUAPLANING: traction_ctrl CPU surge ramp"
                : "PEDESTRIAN: aeb_ctrl CPU surge ramp");
        }
        if (!g_step_done[3] && dt >= 40000LL) {
            g_step_done[3] = 1;
            g_ramp_active = 0;
            qcrit_inject_work(0, 0);
            qcrit_log_event("SCN", "Safety task surge cleared");
        }
        if (!g_step_done[4] && dt >= 44000LL) {
            g_step_done[4] = 1;
            qcrit_inject_work(4, 20000000LL * SCN_TIME_SCALE);
            qcrit_log_event("SCN", g_scn_id == 0
                ? "TIRE SENSOR DROP: T4 overload -> T0 fallback"
                : "LIDAR BLINDING: T4 overload -> T0 fallback");
        }
        if (!g_step_done[5] && dt >= 52000LL) {
            g_step_done[5] = 1;
            clear_all_local();
            qcrit_log_event("SCN", "All faults cleared -> restoring FULL modes");
        }
        if (!g_step_done[6] && dt >= 60000LL) {
            g_step_done[6] = 1;
            qcrit_log_event("SCN", "Demo cycle done (press [r] replay or [1-7])");
        }
    } else {
        /* Section 9.2: Timeline stress (40 s) */
        if (!g_step_done[0] && dt >= 10000LL) {
            g_step_done[0] = 1;
            qcrit_inject_work(0, 4500000LL * SCN_TIME_SCALE);
            qcrit_log_event("SCN", "CRITICAL OVERLOAD: T0 surge -> SAFE STATE");
        }
        if (!g_step_done[1] && dt >= 20000LL) {
            g_step_done[1] = 1;
            qcrit_inject_runaway(5);
            qcrit_log_event("SCN", "RUNAWAY FAULT: T5 spinning -> Enforcer abort");
        }
        if (!g_step_done[2] && dt >= 30000LL) {
            g_step_done[2] = 1;
            clear_all_local();
            qcrit_log_event("SCN", "Faults cleared -> smooth recovery");
        }
        if (!g_step_done[3] && dt >= 40000LL) {
            g_step_done[3] = 1;
            qcrit_log_event("SCN", "Stress timeline complete");
            qcrit_request_stop();
        }
    }
}

void scn_key(int ch)
{
    if (ch <= 0) return;
    switch (ch) {
        case '1':
            qcrit_inject_work(0, 2000000LL * SCN_TIME_SCALE);
            qcrit_log_event("KEY", "[1] Safety step surge on T0");
            break;
        case '2':
            start_ramp(0, 2000000LL * SCN_TIME_SCALE, 6000LL, -1);
            qcrit_log_event("KEY", "[2] Gradual ramp surge on T0 (6s)");
            break;
        case '3':
            qcrit_inject_interference(40);
            qcrit_log_event("KEY", "[3] Cross-core memory contention (+40)");
            break;
        case '4':
            qcrit_inject_runaway(5);
            qcrit_log_event("KEY", "[4] Runaway spin on T5 -> L1 Enforcer");
            break;
        case '5':
            qcrit_inject_gov_stall(3000);
            qcrit_log_event("KEY", "[5] Governor stall 3s -> L1 watchdog guard");
            break;
        case '6':
            qcrit_inject_work(0, 4500000LL * SCN_TIME_SCALE);
            qcrit_log_event("KEY", "[6] Heavy overload on T0 -> SAFE STATE");
            break;
        case '7':
            qcrit_inject_work(4, 20000000LL * SCN_TIME_SCALE);
            qcrit_log_event("KEY", "[7] Sensor overload T4 -> T0 fallback");
            break;
        case 'a':
        case 'A':
            g_auto = !g_auto;
            qcrit_log_event("KEY", g_auto ? "[a] Auto-timeline ON" : "[a] Manual mode (keys 1-7)");
            break;
        case 'r':
        case 'R':
            clear_all_local();
            memset(g_step_done, 0, sizeof(g_step_done));
            g_tl_base_ms = (g_last_t_ms > SCN_T0_MS) ? g_last_t_ms : SCN_T0_MS;
            g_auto = 1;
            g_paused = 0;
            qcrit_log_event("KEY", "[r] Replaying automated demo timeline");
            break;
        case 'c':
        case 'C':
            clear_all_local();
            qcrit_log_event("KEY", "[c] All faults cleared -> recovering");
            break;
        case 'p':
        case 'P':
            g_paused = !g_paused;
            qcrit_log_event("KEY", g_paused ? "[p] Timeline paused" : "[p] Timeline resumed");
            break;
        case 'q':
        case 'Q':
            qcrit_request_stop();
            break;
        default:
            break;
    }
}

int scn_is_paused(void)
{
    return g_paused;
}

int scn_is_auto(void)
{
    return g_auto;
}

const char *scn_name(void)
{
    return (g_scn_id == 0) ? "f1" : "adas";
}

const char *scn_timeline_name(void)
{
    return (g_tl_id == 0) ? "rain" : "stress";
}

const char *scn_task_name(int id)
{
    if (id < 0 || id >= g_scn_ntasks) return "?";
    return g_scn_specs[id].name;
}

int scn_task_tier(int id)
{
    if (id < 0 || id >= g_scn_ntasks) return 0;
    return g_scn_specs[id].tier;
}

int scn_task_core(int id)
{
    if (id < 0 || id >= g_scn_ntasks) return 0;
    return g_scn_specs[id].core;
}

int scn_task_prio(int id)
{
    if (id < 0 || id >= g_scn_ntasks) return 0;
    return g_scn_specs[id].prio;
}

int64_t scn_task_deadline_ns(int id)
{
    if (id < 0 || id >= g_scn_ntasks) return 0;
    return g_scn_specs[id].deadline_ns;
}
