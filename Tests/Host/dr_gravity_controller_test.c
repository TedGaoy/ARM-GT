#include "dr_gravity_controller.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned failures;
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); ++failures; } } while (0)

static dr_gravity_controller_config_t config(void)
{
    dr_gravity_controller_config_t cfg = {0};
    unsigned i;
    cfg.configured = 1u; cfg.scale = 1.0f;
    cfg.ramp_in_ms = 100u; cfg.ramp_out_ms = 20u;
    for (i = 0u; i < 6u; ++i)
    {
        cfg.active_limit_nm[i] = 2.0f;
        cfg.continuous_limit_nm[i] = 2.0f;
        cfg.slew_nm_s[i] = 1.0f;
    }
    return cfg;
}

static void update(dr_gravity_controller_t *c, const dr_gravity_controller_config_t *cfg,
                   const dr_gravity_controller_input_t *in, dr_gravity_controller_output_t *out)
{
    float previous[6];
    unsigned i;
    memcpy(previous, c->previous, sizeof(previous));
    CHECK(DrGravityController_Update(c, cfg, in, out) == 1u);
    for (i = 0u; i < 6u; ++i)
    {
        CHECK(isfinite(out->torque_nm[i]));
        CHECK(fabsf(out->torque_nm[i]) <= cfg->active_limit_nm[i] + 1e-6f);
        CHECK(fabsf(out->torque_nm[i] - previous[i]) <= cfg->slew_nm_s[i] * in->dt_s + 1e-6f);
    }
}

static void test_ready_and_exit(float filter_hz)
{
    dr_gravity_controller_t c;
    dr_gravity_controller_config_t cfg = config();
    dr_gravity_controller_input_t in = {0};
    dr_gravity_controller_output_t out;
    unsigned i, n;
    cfg.filter_hz = filter_hz;
    in.enable = 1u; in.dt_s = 0.01f;
    /* No model yet: do not consume enable or unavailable NaN targets. */
    for (i = 0u; i < 6u; ++i) in.compensation_nm[i] = NAN;
    DrGravityController_Init(&c);
    for (n = 0u; n < 10u; ++n) update(&c, &cfg, &in, &out);
    CHECK(out.state == DR_GRAVITY_DISABLED && out.ownership_active == 0u);
    in.ready = 1u;
    for (i = 0u; i < 6u; ++i) in.compensation_nm[i] = i % 2u ? -0.8f : 0.8f;
    for (n = 0u; n < 120u; ++n) update(&c, &cfg, &in, &out);
    CHECK(out.state == DR_GRAVITY_ACTIVE && out.ownership_active == 1u);
    CHECK(out.torque_nm[0] > 0.79f && out.torque_nm[1] < -0.79f);
    /* Ready loss freezes the last output; no fresh target is required to exit. */
    in.ready = 0u;
    for (i = 0u; i < 6u; ++i) in.compensation_nm[i] = NAN;
    update(&c, &cfg, &in, &out);
    update(&c, &cfg, &in, &out);
    CHECK(out.state == DR_GRAVITY_RAMP_OUT && out.zero_reached == 0u);
    CHECK(fabsf(out.torque_nm[0]) > 0.7f); /* 20 ms timer cannot override slew. */
    in.ready = 1u;
    for (i = 0u; i < 6u; ++i) in.compensation_nm[i] = -1.0f;
    for (n = 0u; n < 120u && out.zero_reached == 0u; ++n)
        update(&c, &cfg, &in, &out);
    CHECK(out.state == DR_GRAVITY_ZERO_CONFIRM && out.ownership_active == 1u);
    for (n = 0u; n < 5u; ++n)
    {
        update(&c, &cfg, &in, &out);
        CHECK(out.state == DR_GRAVITY_ZERO_CONFIRM && out.torque_nm[0] == 0.0f);
    }
    DrGravityController_ConfirmZeroSent(&c);
    update(&c, &cfg, &in, &out);
    CHECK(out.state == DR_GRAVITY_RAMP_IN && out.torque_nm[0] < 0.0f);
    /* Normal disable during ramp-in also exits without resetting to a target. */
    in.enable = 0u;
    for (n = 0u; n < 120u && out.zero_reached == 0u; ++n) update(&c, &cfg, &in, &out);
    CHECK(out.zero_reached == 1u);
    DrGravityController_ConfirmZeroSent(&c);
    update(&c, &cfg, &in, &out);
    CHECK(out.state == DR_GRAVITY_DISABLED && out.ownership_active == 0u);
}

static void test_invalid_and_clamp(void)
{
    dr_gravity_controller_t c;
    dr_gravity_controller_config_t cfg = config();
    dr_gravity_controller_input_t in = {0};
    dr_gravity_controller_output_t out;
    unsigned n;
    in.enable = in.ready = 1u; in.dt_s = 0.01f;
    in.compensation_nm[0] = 10.0f; in.compensation_nm[1] = -10.0f;
    DrGravityController_Init(&c);
    for (n = 0u; n < 250u; ++n) update(&c, &cfg, &in, &out);
    CHECK(out.clamp_mask == 3u && out.torque_nm[0] == 2.0f && out.torque_nm[1] == -2.0f);
    DrGravityController_ConfirmZeroSent(&c);
    CHECK(c.state == DR_GRAVITY_ACTIVE); /* Cannot release a nonzero owner. */
    in.compensation_nm[5] = INFINITY;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u);
    CHECK(out.state == DR_GRAVITY_FAULTED && out.ownership_active == 0u);
    in.compensation_nm[5] = 0.0f;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u); /* Latched. */
    DrGravityController_Init(&c);
    in.estop = 1u;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u);
    CHECK(out.state == DR_GRAVITY_FAULTED && out.torque_nm[0] == 0.0f);
    in.estop = 0u;
    DrGravityController_Init(&c); in.dt_s = 0.0f;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u);
    DrGravityController_Init(&c); in.dt_s = NAN;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u);
    DrGravityController_Init(&c); in.dt_s = 0.01f; cfg.scale = -1.0f;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u);
    DrGravityController_Init(&c); cfg.scale = FLT_MAX;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u);
    DrGravityController_Init(&c); cfg = config(); cfg.filter_hz = FLT_MAX;
    update(&c, &cfg, &in, &out); /* Filter alpha remains finite. */
    DrGravityController_Init(&c); cfg.slew_nm_s[0] = FLT_MAX; in.dt_s = FLT_MAX;
    CHECK(DrGravityController_Update(&c, &cfg, &in, &out) == 0u);
    CHECK(DrGravityController_Update(NULL, &cfg, &in, &out) == 0u);
    CHECK(DrGravityController_Update(&c, NULL, &in, &out) == 0u);
    CHECK(DrGravityController_Update(&c, &cfg, NULL, &out) == 0u);
    CHECK(DrGravityController_Update(&c, &cfg, &in, NULL) == 0u);
}

int main(void)
{
    test_ready_and_exit(0.0f);
    test_ready_and_exit(3.0f);
    test_invalid_and_clamp();
    return failures == 0u ? 0 : 1;
}

