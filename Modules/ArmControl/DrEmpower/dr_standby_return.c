#include "dr_standby_return.h"
#include "dr_standby_limits.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ALL_AXES_MASK 0x3fu
static const uint8_t s_stages[] = {DR_STANDBY_PAIR_MASK, DR_STANDBY_REST_MASK};
#define STAGE_COUNT (sizeof(s_stages) / sizeof(s_stages[0]))

void DrStandbyReturn_Init(dr_standby_return_t *ctx, uint32_t boot_ms,
                          const dr_standby_config_t *config)
{
    uint8_t i;
    if (ctx == NULL) return;
    *ctx = (dr_standby_return_t){.state = DR_STANDBY_ABORTED, .boot_ms = boot_ms,
                               .abort_reason = DR_STANDBY_REASON_CONFIG};
    if (config == NULL || config->axis_timeout_ms == 0u || config->axis_timeout_ms > INT32_MAX ||
        !isfinite(config->speed_limit_deg_s) || config->speed_limit_deg_s <= 0.0f ||
        config->speed_limit_deg_s > 25.0f) return;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        if (!isfinite(config->target_deg[i])) return;
    ctx->config = *config;
    ctx->state = DR_STANDBY_WAIT_START;
    ctx->abort_reason = DR_STANDBY_REASON_NONE;
}

uint8_t DrStandbyTrajectory_Init(dr_standby_trajectory_t *t, uint8_t mask,
                                 const float start[6], const float target[6], float vmax, float accel)
{
    uint8_t i;
    if (t == NULL) return 0u;
    memset(t, 0, sizeof(*t));
    if (start == NULL || target == NULL || mask == 0u || (mask & 0xc0u) != 0u ||
        !isfinite(vmax) || vmax <= 0.0f || vmax > 25.0f ||
        !isfinite(accel) || accel <= 0.0f) return 0u;
    t->mask = mask;
    for (i = 0u; i < 6u; ++i)
    {
        if (!isfinite(start[i]) || !isfinite(target[i])) return 0u;
        t->start_deg[i] = start[i];
        if ((mask & (1u << i)) != 0u)
        {
            t->delta_deg[i] = target[i] - start[i];
            if (!isfinite(t->delta_deg[i])) return 0u;
            t->distance_deg = fmaxf(t->distance_deg, fabsf(t->delta_deg[i]));
        }
    }
    t->accel_deg_s2 = accel;
    t->cruise_deg_s = fminf(vmax, sqrtf(t->distance_deg * accel));
    t->ramp_s = t->cruise_deg_s / accel;
    t->total_s = t->distance_deg > 0.0f ?
        t->ramp_s + t->distance_deg / t->cruise_deg_s : 0.0f;
    if (!isfinite(t->total_s)) return 0u;
    t->configured = 1u;
    return 1u;
}

uint8_t DrStandbyTrajectory_Sample(const dr_standby_trajectory_t *t, float elapsed,
                                  float angle[6], float velocity[6], uint8_t *finished)
{
    float distance, speed, progress, time;
    uint8_t i;
    if (t == NULL || t->configured != 1u || angle == NULL || velocity == NULL ||
        finished == NULL || !isfinite(elapsed) || elapsed < 0.0f) return 0u;
    *finished = elapsed >= t->total_s;
    time = fminf(elapsed, t->total_s);
    if (*finished != 0u) { distance = t->distance_deg; speed = 0.0f; }
    else if (time < t->ramp_s)
    { distance = 0.5f * t->accel_deg_s2 * time * time; speed = t->accel_deg_s2 * time; }
    else if (time <= t->total_s - t->ramp_s)
    {
        distance = 0.5f * t->cruise_deg_s * t->ramp_s + t->cruise_deg_s * (time - t->ramp_s);
        speed = t->cruise_deg_s;
    }
    else
    {
        const float remaining = t->total_s - time;
        distance = t->distance_deg - 0.5f * t->accel_deg_s2 * remaining * remaining;
        speed = t->accel_deg_s2 * remaining;
    }
    progress = t->distance_deg > 0.0f ? distance / t->distance_deg : 1.0f;
    progress = fminf(1.0f, fmaxf(0.0f, progress));
    for (i = 0u; i < 6u; ++i)
    {
        const float ratio = t->distance_deg > 0.0f ? t->delta_deg[i] / t->distance_deg : 0.0f;
        angle[i] = t->start_deg[i] + t->delta_deg[i] * progress;
        velocity[i] = ratio * speed;
    }
    return 1u;
}

static uint8_t within_target(const dr_standby_return_t *ctx,
                             const dr_standby_feedback_t *feedback, uint8_t axis)
{
    return fabsf(feedback->angle_deg[axis] - ctx->config.target_deg[axis]) <=
           DR_STANDBY_TARGET_TOLERANCE_DEG;
}

uint8_t DrStandby_SelectEquivalent(float orientation, float current, uint8_t limited,
                                   float min, float max, float *target)
{
    float delta, chosen;
    if (target == NULL || !isfinite(orientation) || !isfinite(current)) return 0u;
    delta = remainderf(remainderf(orientation, 360.0f) - remainderf(current, 360.0f), 360.0f);
    if (delta == -180.0f) delta = 180.0f;
    chosen = current + delta;
    if (limited != 0u)
    {
        if (!isfinite(min) || !isfinite(max) || min > max) return 0u;
        if (chosen < min) chosen += 360.0f * ceilf((min - chosen) / 360.0f);
        if (chosen > max) chosen -= 360.0f * ceilf((chosen - max) / 360.0f);
        if (chosen < min || chosen > max) return 0u;
    }
    if (!isfinite(chosen)) return 0u;
    *target = chosen;
    return 1u;
}

dr_standby_plan_t DrStandbyReturn_Update(dr_standby_return_t *ctx, uint32_t now_ms,
                                        const dr_standby_feedback_t *feedback)
{
    dr_standby_plan_t plan = {.state = DR_STANDBY_ABORTED};
    uint8_t i, mask, reached = 1u, ready = 0u;
    dr_standby_reason_t reason = DR_STANDBY_REASON_FEEDBACK;
    uint8_t fault_id = 0u;
    if (ctx == NULL) return plan;
    if (ctx->state == DR_STANDBY_ABORTED || ctx->state == DR_STANDBY_DONE)
    {
        plan.state = ctx->state;
        return plan;
    }
    if (feedback != NULL && feedback->stop_requested != 0u)
    {
        reason = DR_STANDBY_REASON_STOP;
        goto abort;
    }
    if (feedback != NULL && feedback->fresh_valid_mask != ALL_AXES_MASK)
    {
        for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
            if ((feedback->fresh_valid_mask & (1u << i)) == 0u)
            { fault_id = (uint8_t)(i + 1u); break; }
    }
    else if (feedback != NULL && feedback->path_ready == 0u) reason = DR_STANDBY_REASON_PATH;
    if (feedback != NULL && feedback->fresh_valid_mask == ALL_AXES_MASK && feedback->path_ready != 0u)
    {
        ready = 1u;
        for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        {
            if (!isfinite(feedback->angle_deg[i]) || !isfinite(feedback->speed_rpm[i]))
                reason = DR_STANDBY_REASON_NONFINITE;
#if DR_STANDBY_SPEED_ABORT_ENABLED != 0
            else if (fabsf(feedback->speed_rpm[i]) > DR_STANDBY_SPEED_ABORT_RPM)
                reason = DR_STANDBY_REASON_SPEED;
#endif
            else continue;
            fault_id = (uint8_t)(i + 1u);
            ready = 0u;
            break;
        }
    }
    if (ctx->state == DR_STANDBY_WAIT_START)
    {
        if (ready == 0u || (uint32_t)(now_ms - ctx->boot_ms) < DR_STANDBY_START_DELAY_MS)
        {
            plan.state = ctx->state;
            return plan;
        }
        ctx->state = DR_STANDBY_APPROACH;
        ctx->phase_ms = now_ms;
    }
    if (ready == 0u) goto abort;
    if (ctx->step >= STAGE_COUNT) { reason = DR_STANDBY_REASON_STEP; goto abort; }
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        if ((ctx->completed_mask & (1u << i)) != 0u && !within_target(ctx, feedback, i))
        {
            reason = DR_STANDBY_REASON_DRIFT;
            fault_id = (uint8_t)(i + 1u);
            goto abort;
        }
    if (ctx->state == DR_STANDBY_PAUSE_AFTER_PAIR)
    {
        if ((uint32_t)(now_ms - ctx->phase_ms) < DR_STANDBY_PAIR_PAUSE_MS)
        {
            plan.state = ctx->state;
            return plan;
        }
        ctx->state = DR_STANDBY_APPROACH;
        ctx->phase_ms = now_ms;
    }
    mask = s_stages[ctx->step];
    if ((uint32_t)(now_ms - ctx->phase_ms) >= ctx->config.axis_timeout_ms)
    {
        reason = DR_STANDBY_REASON_AXIS_TIMEOUT;
        for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
            if ((mask & (1u << i)) != 0u && !within_target(ctx, feedback, i))
            { fault_id = (uint8_t)(i + 1u); break; }
        goto abort;
    }
    if ((mask & 0x20u) != 0u && ctx->j6_target_resolved == 0u)
    {
        if (!DrStandby_SelectEquivalent(ctx->config.target_deg[5], feedback->angle_deg[5],
                feedback->j6_limited, feedback->j6_min_deg, feedback->j6_max_deg,
                &ctx->config.target_deg[5]))
        { reason = DR_STANDBY_REASON_RANGE; fault_id = 6u; goto abort; }
        ctx->j6_target_resolved = 1u;
    }
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        if ((mask & (1u << i)) != 0u && !within_target(ctx, feedback, i)) reached = 0u;
    if (reached != 0u && feedback->segment_in_progress == 0u)
    {
        ctx->completed_mask |= mask;
        ++ctx->step;
        ctx->phase_ms = now_ms;
        if (ctx->step == STAGE_COUNT) ctx->state = DR_STANDBY_DONE;
        else if (ctx->step == 1u) ctx->state = DR_STANDBY_PAUSE_AFTER_PAIR;
    }
    else
    {
        plan.target_mask = mask;
        plan.speed_limit_rpm = ctx->config.speed_limit_deg_s / 6.0f;
    }
    plan.state = ctx->state;
    return plan;
abort:
    ctx->state = DR_STANDBY_ABORTED;
    ctx->abort_reason = reason;
    ctx->abort_can_id = fault_id;
    return plan;
}
