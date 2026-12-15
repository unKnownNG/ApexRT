#ifndef QCRIT_RTA_H
#define QCRIT_RTA_H

#include "types.h"

void rta_init(void);
int  rta_m_other(const Config *cfg, int core);
int  rta_check(const Config *cfg, const RtaInputs *in, RtaResult *out);
void cfg_normalize(Config *c);
int  solve_config(const RtaInputs *in, Config *out);
int  cfg_loss(const Config *c);
int  cfg_loss_max(void);
int  rta_selftest(void);

#endif
