#include "telemetry_task.h"

#include "bsp_uart.h"
#include "cmsis_os2.h"
#include "dr_arm_diagnostics_snapshot.h"
#include "dr_telemetry_format.h"
#include "self_ctrl_app_config.h"
#if SELF_CTRL_MODEL_OBSERVER != 0
#include "stm32f1xx_hal.h"
#include "dr_model_observer.h"
#include "dr_runtime_user_config.h"
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0
#include "dr_gravity_runtime.h"
#include "dr_gravity_trial_config.h"
#endif

#include <stddef.h>
#include <stdio.h>

void TelemetryTask_Init(void)
{
    BspUart_Init();
#if SELF_CTRL_MODEL_OBSERVER != 0
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
}

#if SELF_CTRL_MODEL_OBSERVER != 0
static void observe_model(dr_arm_diagnostics_snapshot_t *s)
{
    static uint32_t maximum_us;
    dr_native_feedback_t native[DR_ARM_JOINT_COUNT];
    uint8_t i;
    uint8_t fresh_mask;
    uint32_t started, elapsed, snapshot_age;
    if (s->control_mode != DR_ARM_CTRL_STANDBY_HOLD
#if SELF_CTRL_GRAVITY_OUTPUT != 0
        && s->control_mode != DR_ARM_CTRL_GRAVITY_PRELOAD
        && s->control_mode != DR_ARM_CTRL_GRAVITY_ACTIVE
        && s->control_mode != DR_ARM_CTRL_GRAVITY_EXIT
        && s->control_mode != DR_ARM_CTRL_GRAVITY_HOLD
#endif
        ) return;
    snapshot_age = HAL_GetTick() - s->timestamp_ms;
    fresh_mask = s->online_mask & s->valid_mask & s->setup_done_mask;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        native[i].angle_deg = s->joint[i].angle_deg;
        native[i].speed_rpm = s->joint[i].speed_rpm;
        native[i].torque_nm = s->joint[i].torque_nm;
        if (snapshot_age > DR_FEEDBACK_TIMEOUT_MS ||
            s->joint[i].feedback_age_ms > DR_FEEDBACK_TIMEOUT_MS - snapshot_age)
            fresh_mask &= (uint8_t)~(1u << i);
    }
    started = DWT->CYCCNT;
    DrModelObserver_Compute(native, fresh_mask, &s->model_observer);
    elapsed = DWT->CYCCNT - started;
    s->model_timing_valid = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u &&
                            SystemCoreClock >= 1000000u && elapsed != 0u;
    if (s->model_timing_valid != 0u)
    {
        s->model_compute_us = elapsed / (SystemCoreClock / 1000000u);
        if (s->model_compute_us > maximum_us) maximum_us = s->model_compute_us;
        s->model_compute_max_us = maximum_us;
    }
    s->telemetry_stack_free_bytes = osThreadGetStackSpace(osThreadGetId());
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    {
        dr_gravity_target_t target = {
            .source_ms=s->timestamp_ms, .observation=s->model_observer,
            .compute_us=s->model_compute_us, .max_compute_us=s->model_compute_max_us,
            .stack_free_bytes=s->telemetry_stack_free_bytes, .timing_valid=s->model_timing_valid
        };
        DrGravityTarget_Publish(&target);
    }
#endif
}
#endif

void TelemetryTask_Run(void *argument)
{
    uint32_t next=osKernelGetTickCount();
    uint32_t last_telemetry=next-SELF_CTRL_TELEMETRY_PERIOD_MS;
    (void)argument;
    for(;;)
    {
        dr_arm_diagnostics_snapshot_t snapshot; bsp_uart_stats_t stats;
        uint16_t capacity=0u;
        uint8_t *buffer=NULL;
#if SELF_CTRL_GRAVITY_OUTPUT != 0
        dr_arm_diagnostics_snapshot_t model_snapshot;
        if (DrArmDiagnosticsSnapshot_Read(&model_snapshot) != 0u) observe_model(&model_snapshot);
#endif
        if (
#if SELF_CTRL_FAST_POSE
            1u
#else
            (uint32_t)(osKernelGetTickCount()-last_telemetry) >= SELF_CTRL_TELEMETRY_PERIOD_MS
#endif
            )
            buffer=BspUart_Acquire(&capacity);
        if(buffer!=NULL)
        {
            size_t length;
            BspUart_GetStats(&stats);
            if(DrArmDiagnosticsSnapshot_Read(&snapshot)==0u) snapshot=(dr_arm_diagnostics_snapshot_t){0};
#if SELF_CTRL_MODEL_OBSERVER != 0 && SELF_CTRL_GRAVITY_OUTPUT == 0
            observe_model(&snapshot);
#endif
#if SELF_CTRL_FAST_POSE
            length=0u;
#if SELF_CTRL_GRAVITY_OUTPUT != 0
            {
                const dr_teach_status_t *t=&snapshot.teach;
                int n=snprintf((char *)buffer,capacity,"TR1 sid=%u state=%u ack=%u free=%u ms=%lu err=%u v=3 crc=%u gap=%u rx=%lu over=%lu uart=%lu\r\n",
                    t->session,t->state,t->accepted,t->free,(unsigned long)t->ms,t->error,
                    t->crc_errors,t->sequence_gaps,(unsigned long)stats.rx_bytes,
                    (unsigned long)stats.rx_overflow,(unsigned long)stats.errors);
                if(n>0 && (unsigned)n<capacity)length=(size_t)n;
            }
#endif
            length+=DrTelemetry_FormatPose(&snapshot,(char *)buffer+length,capacity-length);
            if ((uint32_t)(osKernelGetTickCount()-last_telemetry) >= SELF_CTRL_TELEMETRY_PERIOD_MS)
            {
                const size_t detail=DrTelemetry_Format(&snapshot,&stats,(char *)buffer+length,capacity-length);
                if (detail != 0u) length+=detail;
                else
                {
                    /* Preserve a full diagnostic at maximum counters even if
                     * it cannot share the fixed buffer with a fast pose. */
                    length=DrTelemetry_Format(&snapshot,&stats,(char *)buffer,capacity);
                }
                last_telemetry=osKernelGetTickCount();
            }
#else
            length=DrTelemetry_Format(&snapshot,&stats,(char *)buffer,capacity);
#endif
            if((length==0u)||(length>SELF_CTRL_TELEMETRY_MAX_BYTES))BspUart_Release();
            else (void)BspUart_Commit((uint16_t)length);
#if !SELF_CTRL_FAST_POSE
            last_telemetry=osKernelGetTickCount();
#endif
        }
#if SELF_CTRL_FAST_POSE
        next+=SELF_CTRL_POSE_STREAM_PERIOD_MS;
        if((int32_t)(osKernelGetTickCount()-next)>=0)next=osKernelGetTickCount()+SELF_CTRL_POSE_STREAM_PERIOD_MS;
#else
        next+=SELF_CTRL_TELEMETRY_PERIOD_MS;
        if((int32_t)(osKernelGetTickCount()-next)>=0)next=osKernelGetTickCount()+SELF_CTRL_TELEMETRY_PERIOD_MS;
#endif
        (void)osDelayUntil(next);
    }
}
