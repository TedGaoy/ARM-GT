#include "dr_gravity_controller.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void DrGravityController_Init(dr_gravity_controller_t *c)
{
    if (c != NULL) memset(c, 0, sizeof(*c));
}

static uint8_t valid_config(const dr_gravity_controller_config_t *c)
{
    uint8_t i;
    if (c->configured != 1u || !isfinite(c->scale) || c->scale < 0.0f ||
        !isfinite(c->filter_hz) || c->filter_hz < 0.0f ||
        c->ramp_in_ms == 0u || c->ramp_out_ms == 0u) return 0u;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        if (!isfinite(c->active_limit_nm[i]) || !isfinite(c->continuous_limit_nm[i]) ||
            !isfinite(c->slew_nm_s[i]) || c->active_limit_nm[i] <= 0.0f ||
            c->continuous_limit_nm[i] < c->active_limit_nm[i] ||
            c->slew_nm_s[i] <= 0.0f) return 0u;
    return 1u;
}

static uint8_t fault(dr_gravity_controller_t *c, dr_gravity_controller_output_t *out)
{
    c->state = DR_GRAVITY_FAULTED;
    memset(c->filter, 0, sizeof(c->filter));
    memset(c->previous, 0, sizeof(c->previous));
    memset(out, 0, sizeof(*out));
    out->state = DR_GRAVITY_FAULTED;
    return 0u;
}

static float advance_ramp(dr_gravity_controller_t *c, uint32_t duration, float dt)
{
    const float end = (float)duration;
    /* Compare in seconds before multiplying, including very large finite dt. */
    if (dt >= (end - c->ramp_ms) * 0.001f) c->ramp_ms = end;
    else c->ramp_ms += dt * 1000.0f;
    return c->ramp_ms / end;
}

uint8_t DrGravityController_Update(dr_gravity_controller_t *c,
                                   const dr_gravity_controller_config_t *cfg,
                                   const dr_gravity_controller_input_t *in,
                                   dr_gravity_controller_output_t *out)
{
    uint8_t i, all_zero = 1u;
    float factor = 0.0f, alpha = 1.0f;
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (c == NULL || cfg == NULL || in == NULL || out == NULL) return 0u;
    if (!valid_config(cfg) || !isfinite(in->dt_s) || in->dt_s <= 0.0f ||
        in->estop != 0u || c->state == DR_GRAVITY_FAULTED ||
        (unsigned)c->state > DR_GRAVITY_FAULTED) return fault(c, out);

    if (c->state == DR_GRAVITY_DISABLED && in->enable != 0u && in->ready != 0u)
    {
        c->state = DR_GRAVITY_RAMP_IN;
        c->ramp_ms = 0.0f;
    }
    if ((c->state == DR_GRAVITY_RAMP_IN || c->state == DR_GRAVITY_ACTIVE) &&
        (in->enable == 0u || in->ready == 0u))
    {
        /* Freeze the actual last requested output. An unavailable model is
         * never consumed while leaving; renewed enable waits for zero ACK. */
        memcpy(c->ramp_out_start, c->previous, sizeof(c->previous));
        c->ramp_ms = 0.0f;
        c->state = DR_GRAVITY_RAMP_OUT;
    }
    if (c->state == DR_GRAVITY_RAMP_IN)
    {
        factor = advance_ramp(c, cfg->ramp_in_ms, in->dt_s);
        if (factor == 1.0f) c->state = DR_GRAVITY_ACTIVE;
    }
    else if (c->state == DR_GRAVITY_ACTIVE) factor = 1.0f;
    else if (c->state == DR_GRAVITY_RAMP_OUT)
        factor = 1.0f - advance_ramp(c, cfg->ramp_out_ms, in->dt_s);

    if (c->state == DR_GRAVITY_RAMP_IN || c->state == DR_GRAVITY_ACTIVE)
    {
        /* Numerically stable alpha for large finite dt or bandwidth. */
        if (cfg->filter_hz > 0.0f)
            alpha = 1.0f / (1.0f + (1.0f / cfg->filter_hz) / in->dt_s / 6.28318530718f);
    }
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        float target = 0.0f, step, delta;
        if (c->state == DR_GRAVITY_RAMP_IN || c->state == DR_GRAVITY_ACTIVE)
        {
            target = in->compensation_nm[i] * cfg->scale;
            if (!isfinite(in->compensation_nm[i]) || !isfinite(target)) return fault(c, out);
            if (target > cfg->active_limit_nm[i])
            { target = cfg->active_limit_nm[i]; out->clamp_mask |= (uint8_t)(1u << i); }
            if (target < -cfg->active_limit_nm[i])
            { target = -cfg->active_limit_nm[i]; out->clamp_mask |= (uint8_t)(1u << i); }
            target *= factor;
            c->filter[i] += alpha * (target - c->filter[i]);
            target = c->filter[i];
        }
        else if (c->state == DR_GRAVITY_RAMP_OUT)
        {
            target = c->ramp_out_start[i] * factor;
            c->filter[i] = target;
        }
        step = cfg->slew_nm_s[i] * in->dt_s;
        if (!isfinite(step)) return fault(c, out);
        delta = target - c->previous[i];
        if (delta > step)
        { target = c->previous[i] + step; out->rate_mask |= (uint8_t)(1u << i); }
        else if (delta < -step)
        { target = c->previous[i] - step; out->rate_mask |= (uint8_t)(1u << i); }
        if (!isfinite(target)) return fault(c, out);
        c->previous[i] = target;
        out->torque_nm[i] = target;
        if (target != 0.0f) all_zero = 0u;
    }
    /* Elapsed ramp time is not proof of zero: let slew limiting finish. */
    if (c->state == DR_GRAVITY_RAMP_OUT && factor == 0.0f && all_zero != 0u)
        c->state = DR_GRAVITY_ZERO_CONFIRM;
    c->last_enable = in->enable;
    out->state = c->state;
    out->ownership_active = c->state != DR_GRAVITY_DISABLED;
    out->zero_reached = c->state == DR_GRAVITY_ZERO_CONFIRM;
    return 1u;
}

void DrGravityController_ConfirmZeroSent(dr_gravity_controller_t *c)
{
    if (c != NULL && c->state == DR_GRAVITY_ZERO_CONFIRM) DrGravityController_Init(c);
}

