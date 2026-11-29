#include "dr_arm_diagnostics_snapshot.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stddef.h>
#include <string.h>

static dr_arm_diagnostics_snapshot_t s_snapshot;
static uint8_t s_initialized;
#if SELF_CTRL_GRAVITY_OUTPUT != 0
static dr_gravity_target_t s_target;
static uint8_t s_target_valid;

void DrGravityTarget_Publish(const dr_gravity_target_t *target)
{
    if (target == NULL) return;
    taskENTER_CRITICAL();
    s_target = *target;
    s_target_valid = 1u;
    taskEXIT_CRITICAL();
}

uint8_t DrGravityTarget_Read(dr_gravity_target_t *target)
{
    uint8_t valid;
    if (target == NULL) return 0u;
    taskENTER_CRITICAL();
    *target = s_target;
    valid = s_target_valid;
    taskEXIT_CRITICAL();
    return valid;
}
#endif

void DrArmDiagnosticsSnapshot_Init(void)
{
    memset(&s_snapshot,0,sizeof(s_snapshot));
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    memset(&s_target,0,sizeof(s_target));
    s_target_valid=0u;
#endif
    s_initialized=1u;
}

void DrArmDiagnosticsSnapshot_Publish(const dr_arm_diagnostics_snapshot_t *snapshot)
{
    if((snapshot==NULL)||(s_initialized==0u))return;
    taskENTER_CRITICAL();
    s_snapshot=*snapshot;
    taskEXIT_CRITICAL();
}

uint8_t DrArmDiagnosticsSnapshot_Read(dr_arm_diagnostics_snapshot_t *snapshot)
{
    if((snapshot==NULL)||(s_initialized==0u))return 0u;
    taskENTER_CRITICAL();
    *snapshot=s_snapshot;
    taskEXIT_CRITICAL();
    return 1u;
}
