#ifndef DR_STANDBY_EXECUTOR_H
#define DR_STANDBY_EXECUTOR_H

#include "dr_arm_diagnostics_snapshot.h"

void DrStandbyExecutor_Init(uint32_t boot_ms);
void DrStandbyExecutor_Update(dr_arm_diagnostics_snapshot_t *snapshot);

#endif
