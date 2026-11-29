#include "dr_arm_task.h"

#include "cmsis_os2.h"
#include "stm32f1xx_hal.h"
#include "dr_arm_diagnostics_snapshot.h"
#include "dr_arm_feedback_gateway.h"
#include "dr_arm_model.h"
#include "dr_model_config.h"
#include "dr_motor_service.h"
#include "dr_runtime_user_config.h"
#include "self_ctrl_app_config.h"
#if SELF_CTRL_MODEL_OBSERVER != 0
#include "dr_alignment_generated.h"
#endif
#if SELF_CTRL_STANDBY_RETURN != 0
#include "dr_standby_executor.h"
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0
#include "dr_gravity_runtime.h"
#include "dr_teach_runtime.h"
#endif

#include <stddef.h>

uint8_t DrArmTask_Init(void)
{
    DrArmDiagnosticsSnapshot_Init();
#if SELF_CTRL_MODEL_OBSERVER != 0
    static const arm_vec3_t gravity = DR_MODEL_BASE_GRAVITY;
    DrArmModel_InitForBaseGravity(DrModelConfig_Get(), &gravity);
#else
    DrArmModel_Init(DrModelConfig_Get());
#endif
    return (DrMotorService_Init()==DR_MOTOR_SERVICE_OK)?1u:0u;
}

void DrArmTask_Run(void *argument)
{
    uint32_t next=osKernelGetTickCount();
    uint32_t cycles=0u,missed=0u,seq=0u;
#if SELF_CTRL_GRAVITY_OUTPUT != 0 || SELF_CTRL_STATIC_CALIBRATION != 0
    uint32_t last_stack_poll=0u, stack_free=0u;
#endif
    (void)argument;
#if SELF_CTRL_STANDBY_RETURN != 0
    DrStandbyExecutor_Init(HAL_GetTick());
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    DrGravityRuntime_Init();
#endif
    for(;;)
    {
        dr_arm_diagnostics_snapshot_t snapshot;
        uint32_t now=HAL_GetTick();
        DrMotorService_Update(now);
        DrArmFeedbackGateway_Capture(now,++cycles,missed,&snapshot);
#if SELF_CTRL_STANDBY_RETURN != 0
#if SELF_CTRL_GRAVITY_OUTPUT != 0
        if (DrGravityRuntime_Engaged() == 0u)
#endif
        DrStandbyExecutor_Update(&snapshot);
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0
        DrTeachRuntime_Update(&snapshot);
        DrGravityRuntime_Update(&snapshot);
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0 || SELF_CTRL_STATIC_CALIBRATION != 0
        if ((uint32_t)(now-last_stack_poll) >= SELF_CTRL_TELEMETRY_PERIOD_MS)
        {
            stack_free = osThreadGetStackSpace(osThreadGetId());
            last_stack_poll = now;
        }
        snapshot.control_stack_free_bytes = stack_free;
#endif
        snapshot.seq=++seq;
        DrArmDiagnosticsSnapshot_Publish(&snapshot);

        next+=DR_ARM_TASK_PERIOD_MS;
        now=osKernelGetTickCount();
        if((int32_t)(now-next)>=0)
        {
            missed+=(uint32_t)(now-next)/DR_ARM_TASK_PERIOD_MS+1u;
            next=now+DR_ARM_TASK_PERIOD_MS;
        }
        (void)osDelayUntil(next);
    }
}
