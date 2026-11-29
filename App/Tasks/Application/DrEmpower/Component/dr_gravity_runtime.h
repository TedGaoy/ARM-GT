#ifndef DR_GRAVITY_RUNTIME_H
#define DR_GRAVITY_RUNTIME_H

#include "dr_model_observer.h"
#include <stdint.h>

struct dr_arm_diagnostics_snapshot;

typedef enum {
    DR_GC_WAIT=0, DR_GC_PRELOAD, DR_GC_SWITCH, DR_GC_ACTIVE,
    DR_GC_EXIT, DR_GC_CAPTURE, DR_GC_HOLD, DR_GC_FAULT
} dr_gc_state_t;
typedef enum {
    DR_GC_REASON_NONE=0, DR_GC_REASON_REQUEST, DR_GC_REASON_FEEDBACK,
    DR_GC_REASON_MODEL, DR_GC_REASON_NUMBER, DR_GC_REASON_SEND,
    DR_GC_REASON_BUS_OFF, DR_GC_REASON_CONFIG
} dr_gc_reason_t;

typedef struct {
    uint32_t source_ms;
    dr_model_observer_output_t observation;
    uint32_t compute_us, max_compute_us, stack_free_bytes;
    uint8_t timing_valid;
} dr_gravity_target_t;

typedef struct {
    dr_gc_state_t state;
    dr_gc_reason_t exit_reason, fault_reason;
    uint8_t requested, pending_mask, sent_mask, can_torque_mask;
    uint8_t stop_sent_mask, stop_failed_mask, fault_joint;
    uint8_t fault_field; /* 1 angle deg, 2 rpm, 3 native Nm, 4 model target Nm. */
    uint8_t clamp_mask, rate_mask, last_send_result;
    uint32_t fault_ms, cycles_requested, cycles_completed, model_age_ms;
    float fault_value;
    float command_native_nm[6];
    float model_nm[6];
    float gravity_gain[6]; /* Dimensionless; raw model_nm remains unchanged. */
} dr_gravity_runtime_diagnostics_t;

/* The only command producer is DrArmTask. Request changes affect its next
 * transaction boundary; software fault stays latched until explicit init. */
void DrGravityRuntime_Init(void);
void DrGravityRuntime_Request(uint8_t enabled);
uint8_t DrGravityRuntime_Engaged(void);
/* DrArmTask only. Replay uses the existing position+FF transport owner. */
uint8_t DrGravityRuntime_PositionReady(void);
uint8_t DrGravityRuntime_State(void);
uint8_t DrGravityRuntime_Position(const float native_deg[6]);
void DrGravityRuntime_StopPosition(const struct dr_arm_diagnostics_snapshot *snapshot);
void DrGravityRuntime_Update(struct dr_arm_diagnostics_snapshot *snapshot);

/* Single lower-priority model publisher, single control-task reader.
 * These copies use the same short critical sections as diagnostics. */
void DrGravityTarget_Publish(const dr_gravity_target_t *target);
uint8_t DrGravityTarget_Read(dr_gravity_target_t *target);
#endif
