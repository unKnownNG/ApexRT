#ifndef QCRIT_SCENARIOS_H
#define QCRIT_SCENARIOS_H

#include <stdint.h>

int         scn_register(int scenario, int timeline);
void        scn_tick(int64_t t_ms);
void        scn_key(int ch);
int         scn_is_paused(void);
int         scn_is_auto(void);
const char *scn_name(void);
const char *scn_timeline_name(void);
const char *scn_task_name(int id);
int         scn_task_tier(int id);
int         scn_task_core(int id);
int         scn_task_prio(int id);
int64_t     scn_task_deadline_ns(int id);

#endif
