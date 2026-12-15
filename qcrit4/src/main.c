#include "qcrit.h"
#include "scenarios.h"
#include "dashboard.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static void sig_handler(int signo)
{
    (void)signo;
    qcrit_request_stop();
    dash_term_restore();
}

static void sleep_ms_main(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

int main(int argc, char **argv)
{
    int scenario = 0;
    int timeline = 0;
    int arm = ARM_GOVERNOR;
    int duration_s = 0;
    int no_dash = 0;
    int selftest = 0;
    const char *log_dir = "/tmp/qcrit3";
    double cusum_h = 5.0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            i++;
            scenario = (strcmp(argv[i], "adas") == 0) ? 1 : 0;
        } else if (strcmp(argv[i], "--timeline") == 0 && i + 1 < argc) {
            i++;
            timeline = (strcmp(argv[i], "stress") == 0) ? 1 : 0;
        } else if (strcmp(argv[i], "--arm") == 0 && i + 1 < argc) {
            i++;
            if (strcmp(argv[i], "native") == 0) arm = ARM_NATIVE;
            else if (strcmp(argv[i], "ewma") == 0) arm = ARM_EWMA;
            else arm = ARM_GOVERNOR;
        } else if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            duration_s = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--no-dashboard") == 0) {
            no_dash = 1;
        } else if (strcmp(argv[i], "--selftest") == 0) {
            selftest = 1;
        } else if (strcmp(argv[i], "--log-dir") == 0 && i + 1 < argc) {
            log_dir = argv[++i];
        } else if (strcmp(argv[i], "--h") == 0 && i + 1 < argc) {
            cusum_h = atof(argv[++i]);
        }
    }

    if (selftest) {
        int fails = qcrit_selftest();
        printf("Selftest finished: %d failure(s)\n", fails);
        return fails;
    }

    qcrit_config_t cfg;
    cfg.arm = arm;
    cfg.cusum_h = cusum_h;
    cfg.log_dir = log_dir;
    cfg.scenario_name = (scenario == 0) ? "f1" : "adas";
    cfg.timeline_name = (timeline == 0) ? "rain" : "stress";

    if (qcrit_init(&cfg) != 0) {
        fprintf(stderr, "[FATAL] qcrit_init failed\n");
        return 1;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = sig_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    if (scn_register(scenario, timeline) != 0) {
        fprintf(stderr, "[FATAL] scn_register failed\n");
        return 1;
    }

    if (qcrit_start() != 0) {
        fprintf(stderr, "[FATAL] qcrit_start failed\n");
        qcrit_stop();
        return 1;
    }

    if (dash_start(arm, !no_dash) != 0) {
        fprintf(stderr, "[WARN] dash_start failed\n");
    }

    int elapsed_ms = 0;
    while (!qcrit_stop_requested()) {
        sleep_ms_main(100);
        elapsed_ms += 100;
        if (duration_s > 0 && elapsed_ms >= duration_s * 1000) {
            qcrit_request_stop();
        }
    }

    dash_stop();
    qcrit_stop();

    qcrit_snapshot_t fin;
    memset(&fin, 0, sizeof(fin));
    (void)qcrit_get_snapshot(&fin);
    int64_t safety_misses = fin.task[0].misses + fin.task[1].misses;
    printf("\nQCrit 3.0 complete (%s/%s, arm=%s) | Safety misses: %lld | Logs: %s\n",
           cfg.scenario_name, cfg.timeline_name,
           (arm == ARM_NATIVE) ? "native" : (arm == ARM_EWMA ? "ewma" : "governor"),
           (long long)safety_misses,
           log_dir);
    return 0;
}
