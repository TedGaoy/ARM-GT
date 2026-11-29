#include "dr_standby_executor.h"
#include "dr_standby_limits.h"
#include "dr_standby_return.h"
#include "self_ctrl_app_config.h"
#include "dr_runtime_user_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ALL_AXES_MASK 0x3fu

typedef enum { TX_NONE = 0, TX_SEGMENT, TX_HOLD, TX_STOP } pending_kind_t;

static const dr_standby_config_t s_config = {
    .target_deg = {STANDBY_ANGLES}, .speed_limit_deg_s = STANDBY_SPEED_DEG_S,
    .axis_timeout_ms = DR_STANDBY_AXIS_TIMEOUT_MS
};
static dr_standby_return_t s_return;
static dr_standby_abort_snapshot_t s_abort;
static dr_standby_trajectory_t s_trajectory;
static float s_points[6], s_speed_deg_s[6], s_speed_rpm[6];
static uint32_t s_elapsed_ms, s_last_point_ms, s_motion_end_ms, s_settle_ms;
static uint8_t s_motion_started, s_motion_finished, s_settling;
static uint8_t s_point_sent_mask, s_point_finished;
static struct { uint32_t last_ms; uint8_t attempts; } s_stops[DR_ARM_JOINT_COUNT];
static uint8_t s_group_mask, s_hold_mask, s_hold_established, s_hold_pending;
static uint8_t s_stop_mask, s_stop_ok_mask, s_stop_unknown_mask, s_stop_state;
static uint8_t s_busy;
static uint32_t s_busy_ms;
static pending_kind_t s_pending;
static uint8_t s_pending_mask, s_pending_count, s_command_id;
static float s_command_target;
static uint32_t s_tx_completed_before, s_tx_failed_before, s_pending_ms;
#if SELF_CTRL_STATIC_CALIBRATION != 0
static dr_static_calibration_t s_static_cal;
#endif
#if SELF_CTRL_DIRECTION_PROBE != 0
static const uint8_t s_probe_slots[] = {0u, 3u, 4u, 5u};
static float s_probe_base[DR_ARM_JOINT_COUNT];
static uint8_t s_probe_stage, s_probe_waiting, s_probe_base_valid;
static uint32_t s_probe_hold_ms;
#endif

static uint8_t first_id(uint8_t mask)
{
    uint8_t i;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        if ((mask & (1u << i)) != 0u) return (uint8_t)(i + 1u);
    return 0u;
}

void DrStandbyExecutor_Init(uint32_t boot_ms)
{
    DrStandbyReturn_Init(&s_return, boot_ms, &s_config);
    memset(&s_trajectory, 0, sizeof(s_trajectory));
    memset(s_points, 0, sizeof(s_points));
    memset(s_speed_rpm, 0, sizeof(s_speed_rpm));
    s_motion_started = s_motion_finished = s_settling = 0u;
    s_point_sent_mask = s_point_finished = 0u;
    s_pending_mask = s_pending_count = 0u;
    memset(s_stops, 0, sizeof(s_stops));
    s_abort = (dr_standby_abort_snapshot_t){0};
    s_group_mask = s_hold_mask = s_hold_established = s_hold_pending = 0u;
    s_stop_mask = s_stop_ok_mask = s_stop_unknown_mask = 0u;
    s_stop_state = DR_STANDBY_STOP_NONE;
    s_busy = 0u;
    s_pending = TX_NONE;
    s_command_id = 0u;
    s_command_target = 0.0f;
#if SELF_CTRL_STATIC_CALIBRATION != 0
    DrStaticCalibration_Init(&s_static_cal,s_config.target_deg);
#endif
#if SELF_CTRL_DIRECTION_PROBE != 0
    s_probe_stage = s_probe_waiting = s_probe_base_valid = 0u;
    s_probe_hold_ms = 0u;
    memset(s_probe_base, 0, sizeof(s_probe_base));
#endif
    DrMotorService_SetMotionOwner(DR_MOTION_OWNER_POSITION);
}

#if SELF_CTRL_STATIC_CALIBRATION != 0
static void update_static_calibration(dr_arm_diagnostics_snapshot_t *snapshot)
{
    float target[6];
    const uint8_t holding=snapshot->control_mode==DR_ARM_CTRL_STANDBY_HOLD &&
        s_return.state==DR_STANDBY_DONE && s_pending==TX_NONE && snapshot->can.tx_in_flight==0u;
    if(DrStaticCalibration_Update(&s_static_cal,snapshot->timestamp_ms,holding,
        s_abort.reason!=DR_STANDBY_REASON_NONE,target)!=0u)
    {
        dr_standby_config_t next=s_config;
        memcpy(next.target_deg,target,sizeof(target));
        DrStandbyReturn_Init(&s_return,snapshot->timestamp_ms-DR_STANDBY_START_DELAY_MS,&next);
        s_group_mask=0u;s_motion_started=s_motion_finished=s_settling=0u;
        s_point_sent_mask=s_point_finished=0u;s_elapsed_ms=0u;s_busy=0u;
    }
    snapshot->static_cal=s_static_cal.status;
}
#endif

#if SELF_CTRL_DIRECTION_PROBE != 0
static void update_direction_probe(const dr_arm_diagnostics_snapshot_t *s)
{
    dr_standby_config_t next;
    uint8_t slot, i;
    if (s_return.state == DR_STANDBY_ABORTED || s_abort.reason != DR_STANDBY_REASON_NONE ||
        s_probe_stage >= 9u) return;
    if (s->control_mode != DR_ARM_CTRL_STANDBY_HOLD || s_return.state != DR_STANDBY_DONE ||
        s_pending != TX_NONE || s->can.tx_in_flight != 0u)
    { s_probe_waiting = 0u; return; }
    if (s_probe_waiting == 0u)
    { s_probe_waiting = 1u; s_probe_hold_ms = s->timestamp_ms; return; }
    if ((uint32_t)(s->timestamp_ms - s_probe_hold_ms) < DR_DIRECTION_HOLD_MS) return;
    if (s_probe_base_valid == 0u)
    {
        /* Start from the observed held pose, so already-in-tolerance axes
         * are not pulled to a different target during another axis's probe.
         * Keep native multi-turn feedback intact; do not modify motor zeros. */
        for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i) s_probe_base[i] = s->joint[i].angle_deg;
        s_probe_base_valid = 1u;
    }
    s_probe_waiting = 0u;
    ++s_probe_stage;
    if (s_probe_stage == 9u) return; /* One round only; stay in final position hold. */
    next = s_config;
    memcpy(next.target_deg, s_probe_base, sizeof(s_probe_base));
    slot = s_probe_slots[(s_probe_stage - 1u) / 2u];
    if ((s_probe_stage & 1u) != 0u) next.target_deg[slot] += DR_DIRECTION_STEP_DEG;
    /* Reuse the production return/stream/TX/abort path. J2/J3 targets stay fixed;
     * second-group members with zero displacement only maintain their position.
     * The power-up delay already elapsed; each new phase still retains the
     * existing 400-ms intergroup pause and 100-ms final position confirmation. */
    DrStandbyReturn_Init(&s_return, s->timestamp_ms - DR_STANDBY_START_DELAY_MS, &next);
    s_group_mask = 0u;
    s_motion_started = s_motion_finished = s_settling = 0u;
    s_point_sent_mask = s_point_finished = 0u;
    s_elapsed_ms = 0u;
    s_busy = 0u;
}
#endif

static void abort_return(dr_arm_diagnostics_snapshot_t *s, dr_standby_reason_t reason,
                         uint8_t id, uint8_t result, float target)
{
    if (s_abort.reason == DR_STANDBY_REASON_NONE)
    {
        /* No old point may be retried after ownership switches to stopping. */
        DrMotorService_CancelPending();
        s_stop_mask = s_group_mask;
        if (s_hold_pending != 0u) s_stop_mask |= (uint8_t)(1u << (s_hold_pending - 1u));
        s_abort.reason = reason;
        s_abort.timestamp_ms = s->timestamp_ms;
        s_abort.can_id = id;
        s_abort.active_can_id = first_id(s_stop_mask);
        s_abort.send_result = result;
        s_abort.online_mask = s->online_mask;
        s_abort.valid_mask = s->valid_mask;
        s_abort.setup_mask = s->setup_done_mask;
        if (id >= 1u && id <= DR_ARM_JOINT_COUNT)
        {
            const uint8_t slot = (uint8_t)(id - 1u);
            s_abort.feedback_age_ms = s->joint[slot].feedback_age_ms;
            s_abort.angle_deg = s->joint[slot].angle_deg;
            s_abort.speed_rpm = s->joint[slot].speed_rpm;
            s_abort.target_deg = reason == DR_STANDBY_REASON_SEND ? target :
                ((s_group_mask & (1u << slot)) != 0u ?
                 s_points[slot] : s_return.config.target_deg[slot]);
        }
        /* The cancelled completion belongs to the abandoned command. */
        s_pending = TX_NONE;
        s_hold_pending = 0u;
    }
    s_return.state = DR_STANDBY_ABORTED;
    s->control_mode = DR_ARM_CTRL_STANDBY_ABORT;
    s->standby_abort = s_abort;
}

static void remember_tx(const dr_arm_diagnostics_snapshot_t *s, pending_kind_t kind, uint8_t mask)
{
    s_pending = kind;
    s_pending_mask = mask;
    s_pending_count = (mask & (mask - 1u)) != 0u ? 2u : 1u;
    s_pending_ms = s->timestamp_ms;
    s_tx_completed_before = s->can.tx_completed;
    s_tx_failed_before = s->can.tx_failed;
}

static void harvest_tx(dr_arm_diagnostics_snapshot_t *s)
{
    uint32_t failed, completed;
    pending_kind_t kind;
    if (s_pending == TX_NONE) return;
    failed = s->can.tx_failed - s_tx_failed_before;
    completed = s->can.tx_completed - s_tx_completed_before;
    if (failed != 0u && s_pending != TX_STOP)
    {
        /* A failed member already invalidates the group; cancel its peer
         * now instead of waiting for the peer's completion/timeout. */
        abort_return(s, DR_STANDBY_REASON_SEND,
            (s_pending_mask & (s_pending_mask - 1u)) != 0u ? 0u : first_id(s_pending_mask),
            DR_MOTOR_SERVICE_TX_FAILED, s_command_target);
        return;
    }
    if (failed + completed < s_pending_count)
    {
        if ((uint32_t)(s->timestamp_ms - s_pending_ms) < DR_CAN_TX_WAIT_MS) return;
        kind = s_pending;
        s_pending = TX_NONE;
        if (kind == TX_STOP)
        {
            DrMotorService_CancelPending();
            s_stop_unknown_mask |= s_pending_mask;
            s_stop_state = DR_STANDBY_STOP_UNCONFIRMED;
        }
        else abort_return(s, DR_STANDBY_REASON_SEGMENT_TIMEOUT, first_id(s_pending_mask), 0u, 0.0f);
        return;
    }
    kind = s_pending;
    s_pending = TX_NONE;
    if (kind == TX_STOP)
    {
        if (failed != 0u) s_stop_state = DR_STANDBY_STOP_FAILED;
        else { s_stop_ok_mask |= s_pending_mask; s_stop_state = DR_STANDBY_STOP_NONE; }
    }
    else
    {
        s_hold_mask |= s_pending_mask;
        if (kind == TX_HOLD) s_hold_pending = 0u;
    }
}

static void update_stops(dr_arm_diagnostics_snapshot_t *s)
{
    uint8_t i;
    if (s_stop_mask == 0u) return;
    if ((s_stop_ok_mask & s_stop_mask) == s_stop_mask)
    {
        s_stop_state = DR_STANDBY_STOP_TRANSMITTED;
        return;
    }
    if (s_pending == TX_STOP) { s_stop_state = DR_STANDBY_STOP_QUEUED; return; }
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        const uint8_t bit = (uint8_t)(1u << i);
        dr_motor_service_result_t result;
        if ((s_stop_mask & bit) == 0u || ((s_stop_ok_mask | s_stop_unknown_mask) & bit) != 0u ||
            s_stops[i].attempts >= DR_STANDBY_STOP_ATTEMPTS_MAX) continue;
        if (s_stops[i].attempts != 0u &&
            (uint32_t)(s->timestamp_ms - s_stops[i].last_ms) < DR_STANDBY_STOP_INTERVAL_MS) continue;
        s_stops[i].last_ms = s->timestamp_ms;
        result = s_pending != TX_NONE || s->can.tx_in_flight != 0u ? DR_MOTOR_SERVICE_TX_BUSY :
            DrMotorService_StopStandbyAxis((dr_motor_service_slot_t)i);
        if (result != DR_MOTOR_SERVICE_TX_BUSY) ++s_stops[i].attempts;
        if (result == DR_MOTOR_SERVICE_OK)
        {
            remember_tx(s, TX_STOP, bit);
            s_stop_state = DR_STANDBY_STOP_QUEUED;
        }
        else s_stop_state = result == DR_MOTOR_SERVICE_TX_BUSY ?
            DR_STANDBY_STOP_BUSY : DR_STANDBY_STOP_FAILED;
        return;
    }
    if (s_stop_unknown_mask != 0u) s_stop_state = DR_STANDBY_STOP_UNCONFIRMED;
}

static dr_motor_service_result_t send_points(const dr_arm_diagnostics_snapshot_t *s, uint8_t mask,
                                             pending_kind_t kind)
{
    dr_motor_service_result_t result;
    if (s_pending != TX_NONE || s->can.tx_in_flight != 0u) return DR_MOTOR_SERVICE_TX_BUSY;
    result = DrMotorService_SendStandbyPoints(mask, s->timestamp_ms, s_points, s_speed_rpm);
    if (result == DR_MOTOR_SERVICE_OK)
    {
        remember_tx(s, kind, mask);
        s_command_id = (mask & (mask - 1u)) != 0u ? 0u : first_id(mask);
        s_command_target = s_command_id != 0u ? s_points[s_command_id - 1u] : 0.0f;
    }
    return result;
}

static uint8_t wait_for_mailbox(dr_motor_service_result_t result, uint32_t now)
{
    if (result != DR_MOTOR_SERVICE_TX_BUSY) { s_busy = 0u; return 0u; }
    if (s_busy == 0u) { s_busy = 1u; s_busy_ms = now; }
    return (uint32_t)(now - s_busy_ms) < DR_CAN_TX_WAIT_MS;
}

static uint8_t prepare_group(uint8_t mask, const dr_standby_feedback_t *f)
{
    s_group_mask = mask;
    s_elapsed_ms = 0u;
    s_motion_started = s_motion_finished = s_settling = 0u;
    s_point_sent_mask = s_point_finished = 0u;
    return DrStandbyTrajectory_Init(&s_trajectory, mask, f->angle_deg, s_return.config.target_deg,
                                    s_config.speed_limit_deg_s, DR_STANDBY_ACCEL_RPM_S * 6.0f);
}

static void monitor_group(dr_arm_diagnostics_snapshot_t *s, const dr_standby_feedback_t *f)
{
    uint8_t i, ready = 1u, fault_id = 0u;
    if (s_motion_finished == 0u || s_pending != TX_NONE) return;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        if ((s_group_mask & (1u << i)) == 0u) continue;
        if (fabsf(f->angle_deg[i] - s_return.config.target_deg[i]) > DR_STANDBY_TARGET_TOLERANCE_DEG)
        { ready = 0u; if (fault_id == 0u) fault_id = (uint8_t)(i + 1u); }
    }
    if ((uint32_t)(s->timestamp_ms - s_motion_end_ms) >= DR_STANDBY_SEGMENT_TIMEOUT_MS)
    {
        abort_return(s, DR_STANDBY_REASON_SEGMENT_TIMEOUT, fault_id, 0u, 0.0f);
        return;
    }
    if (ready != 0u && f->fresh_valid_mask == ALL_AXES_MASK && f->path_ready != 0u)
    {
        if (s_settling == 0u) { s_settling = 1u; s_settle_ms = s->timestamp_ms; }
        if ((uint32_t)(s->timestamp_ms - s_settle_ms) >= DR_STANDBY_SETTLE_MS) s_group_mask = 0u;
    }
    else s_settling = 0u;
}

static void submit_group(dr_arm_diagnostics_snapshot_t *s)
{
    uint8_t i, batch_mask = 0u, batch_count = 0u;
    dr_motor_service_result_t result;
    if (s_motion_finished != 0u || s_pending != TX_NONE) return;
    if (s_point_sent_mask == 0u)
    {
        if (s_motion_started != 0u &&
            (uint32_t)(s->timestamp_ms - s_last_point_ms) < DR_STANDBY_POINT_PERIOD_MS) return;
        if (!DrStandbyTrajectory_Sample(&s_trajectory, (float)s_elapsed_ms * 0.001f,
                                        s_points, s_speed_deg_s, &s_point_finished))
        {
            abort_return(s, DR_STANDBY_REASON_CONFIG, 0u, 0u, 0.0f);
            return;
        }
        for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i) s_speed_rpm[i] = s_speed_deg_s[i] / 6.0f;
    }
    /* bxCAN has three mailboxes. A four-axis sample uses two pairs with the
     * same trajectory timestamp; never resample or advance between pairs.
     * Wait for each pair's CAN completion, and stop the whole group on failure. */
    for (i = 0u; i < DR_ARM_JOINT_COUNT && batch_count < 2u; ++i)
        if ((s_group_mask & (1u << i)) != 0u && (s_point_sent_mask & (1u << i)) == 0u)
        { batch_mask |= (uint8_t)(1u << i); ++batch_count; }
    result = send_points(s, batch_mask, TX_SEGMENT);
    if (wait_for_mailbox(result, s->timestamp_ms)) return;
    if (result != DR_MOTOR_SERVICE_OK)
        abort_return(s, DR_STANDBY_REASON_SEND, 0u, (uint8_t)result, 0.0f);
    else
    {
        if (s_point_sent_mask == 0u) s_last_point_ms = s->timestamp_ms;
        s_motion_started = 1u;
        s_point_sent_mask |= batch_mask;
        if (s_point_sent_mask == s_group_mask)
        {
            s_point_sent_mask = 0u;
            s_motion_finished = s_point_finished;
            if (s_motion_finished != 0u) s_motion_end_ms = s->timestamp_ms;
            else s_elapsed_ms += DR_STANDBY_POINT_PERIOD_MS;
        }
    }
}

static void update_hold(dr_arm_diagnostics_snapshot_t *s, const dr_standby_feedback_t *f)
{
    static const uint8_t order[] = {2u, 3u, 1u, 4u, 5u, 6u};
    uint8_t i;
    s->control_mode = DR_ARM_CTRL_STANDBY_HOLD_WAIT;
    if (s_hold_pending != 0u || f->fresh_valid_mask != ALL_AXES_MASK || f->path_ready == 0u) return;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        if (fabsf(f->angle_deg[i] - s_return.config.target_deg[i]) > DR_STANDBY_TARGET_TOLERANCE_DEG)
        {
            if (s_hold_established == 0u)
                abort_return(s, DR_STANDBY_REASON_DRIFT, (uint8_t)(i + 1u), 0u, 0.0f);
            return;
        }
    }
    if (s_hold_mask == ALL_AXES_MASK)
    {
        s_hold_established = 1u;
        s->control_mode = DR_ARM_CTRL_STANDBY_HOLD;
        return;
    }
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        const uint8_t slot = (uint8_t)(order[i] - 1u);
        dr_motor_service_result_t result;
        if ((s_hold_mask & (1u << slot)) != 0u) continue;
        s_points[slot] = f->angle_deg[slot];
        s_speed_rpm[slot] = 0.0f;
        result = send_points(s, (uint8_t)(1u << slot), TX_HOLD);
        if (wait_for_mailbox(result, s->timestamp_ms)) return;
        if (result != DR_MOTOR_SERVICE_OK)
            abort_return(s, DR_STANDBY_REASON_SEND, order[i], (uint8_t)result, f->angle_deg[slot]);
        else s_hold_pending = order[i];
        return;
    }
}

static void update(dr_arm_diagnostics_snapshot_t *s)
{
    dr_standby_feedback_t f = {0};
    dr_standby_plan_t plan;
    uint8_t i, path_id = 0u;
    dr_standby_reason_t path_reason = DR_STANDBY_REASON_NONE;
    DrMotorService_GetJ6Range(&s->j6_range);
    for (i = 0u; i < 2u; ++i) DrMotorService_GetJ12Range(i, &s->j12_range[i]);
    harvest_tx(s);
    if (s_return.state == DR_STANDBY_ABORTED)
    {
        abort_return(s, s_return.abort_reason, s_return.abort_can_id, 0u, 0.0f);
        update_stops(s);
        return;
    }
    f.fresh_valid_mask = s->valid_mask & s->online_mask & s->setup_done_mask;
    f.path_ready = s->can.bus_off == 0u;
    if (f.path_ready == 0u) path_reason = DR_STANDBY_REASON_BUS_OFF;
    if (s->j6_range.state != 1u) f.path_ready = 0u;
    if (s->j12_range[0].state != 1u || s->j12_range[1].state != 1u) f.path_ready = 0u;
#if SELF_CTRL_STATIC_CALIBRATION != 0
    if(DrMotorService_StartupQueriesFinished()==0u)f.path_ready=0u;
    DrMotorService_GetMotorInfo(s->motor_info);
#endif
    f.j6_limited = s->j6_range.limited;
    f.j6_min_deg = s->j6_range.min_deg;
    f.j6_max_deg = s->j6_range.max_deg;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        const dr_motor_native_state_t *j = &s->joint[i];
        f.angle_deg[i] = j->angle_deg;
        f.speed_rpm[i] = j->speed_rpm;
        if (path_reason == DR_STANDBY_REASON_NONE)
        {
            if (j->can_id != DrMotorService_GetExpectedCanId((dr_motor_service_slot_t)i))
                path_reason = DR_STANDBY_REASON_ID;
            else if (!isfinite(j->angle_deg) || !isfinite(j->speed_rpm)) path_reason = DR_STANDBY_REASON_NONFINITE;
            else if (fabsf(j->angle_deg) >= DR_STANDBY_ENCODER_LIMIT_DEG) path_reason = DR_STANDBY_REASON_ENCODER;
            if (path_reason != DR_STANDBY_REASON_NONE) path_id = (uint8_t)(i + 1u);
        }
        if (path_reason != DR_STANDBY_REASON_NONE) f.path_ready = 0u;
    }
    if (s_group_mask != 0u) monitor_group(s, &f);
    if (s_return.state == DR_STANDBY_ABORTED) { update_stops(s); return; }
    f.segment_in_progress = s_group_mask != 0u;
    plan = DrStandbyReturn_Update(&s_return, s->timestamp_ms, &f);
    switch (plan.state)
    {
    case DR_STANDBY_WAIT_START: s->control_mode = DR_ARM_CTRL_STANDBY_WAIT; break;
    case DR_STANDBY_PAUSE_AFTER_PAIR: s->control_mode = DR_ARM_CTRL_STANDBY_PAIR_WAIT; break;
    case DR_STANDBY_DONE: update_hold(s, &f); break;
    case DR_STANDBY_ABORTED:
        if (s_return.abort_reason == DR_STANDBY_REASON_PATH && path_reason != DR_STANDBY_REASON_NONE)
            abort_return(s, path_reason, path_id, 0u, 0.0f);
        else abort_return(s, s_return.abort_reason, s_return.abort_can_id, 0u, 0.0f);
        break;
    default:
        s->control_mode = plan.target_mask == DR_STANDBY_PAIR_MASK ?
            DR_ARM_CTRL_STANDBY_PAIR : DR_ARM_CTRL_STANDBY_RETURN;
        break;
    }
    if (plan.target_mask != 0u)
    {
        if (s_group_mask == 0u && !prepare_group(plan.target_mask, &f))
            abort_return(s, DR_STANDBY_REASON_CONFIG, 0u, 0u, 0.0f);
        if (s_return.state != DR_STANDBY_ABORTED) submit_group(s);
    }
    else s_busy = 0u;
    if (s_return.state == DR_STANDBY_ABORTED) update_stops(s);
}

void DrStandbyExecutor_Update(dr_arm_diagnostics_snapshot_t *s)
{
    uint8_t i;
    if (s == NULL) return;
    update(s);
#if SELF_CTRL_STATIC_CALIBRATION != 0
    update_static_calibration(s);
#endif
#if SELF_CTRL_DIRECTION_PROBE != 0
    update_direction_probe(s);
    s->direction_probe_stage = s_probe_stage;
#else
    s->direction_probe_stage = 0u;
#endif
    s->standby_abort = s_abort;
    s->command_can_id = s_command_id;
    s->command_target_deg = s_command_target;
    s->position_hold_mask = s_hold_mask;
    s->active_axis_mask = s_group_mask;
    s->stop_axis_mask = s_stop_mask;
    s->stop_can_ok_mask = s_stop_ok_mask;
    s->stop_state = s_stop_state;
    s->stop_attempts = 0u;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i) s->stop_attempts += s_stops[i].attempts;
    s->pair_target_deg[0] = s_points[1];
    s->pair_target_deg[1] = s_points[2];
    s->j6_target_deg = s_return.config.target_deg[5];
}
