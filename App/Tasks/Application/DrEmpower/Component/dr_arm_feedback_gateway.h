#ifndef DR_ARM_FEEDBACK_GATEWAY_H
#define DR_ARM_FEEDBACK_GATEWAY_H

#include "dr_arm_diagnostics_snapshot.h"

#include <stdint.h>

void DrArmFeedbackGateway_Capture(uint32_t now_ms,
                                  uint32_t cycle_count,
                                  uint32_t missed_deadlines,
                                  dr_arm_diagnostics_snapshot_t *snapshot);

#endif
