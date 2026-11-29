#include "dr_model_observer.h"
#include "dr_arm_model.h"
#include "dr_mechanical_user_config.h"
#include "dr_model_config.h"
#include "dr_telemetry_format.h"
#include "dr_alignment_generated.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "dr_urdf_gravity_cases.inc"

static unsigned failures;
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); ++failures; } } while (0)

int main(void)
{
    dr_native_feedback_t native[6] = {{0}};
    dr_model_observer_output_t out, baseline;
    dr_arm_diagnostics_snapshot_t s = {0};
    bsp_uart_stats_t uart = {0};
    const arm_vec3_t gravity = DR_MODEL_BASE_GRAVITY;
    const float signs[6] = {1,1,1,1,1,1};
    char buffer[768];
    unsigned i, n;
    size_t length;
    CHECK(DrMechanicalUserConfig_ReadyMask() == 0x3fu);
    for (i = 0u; i < 6u; ++i)
    {
        const dr_joint_adapter_config_t *cfg = DrMechanicalUserConfig_Get((uint8_t)i);
        CHECK(cfg != NULL && cfg->can_id == i+1u);
        CHECK(cfg->position_direction == signs[i] && cfg->velocity_direction == signs[i]);
        CHECK(cfg->torque_configured == 0u);
        native[i].angle_deg = cfg->zero_deg;
    }
    CHECK(DrMechanicalUserConfig_Get(6u) == NULL);
    DrArmModel_InitForBaseGravity(DrModelConfig_Get(), &gravity);
    CHECK(DrArmModel_IsParametersReady() == 1u);
    DrModelObserver_Compute(native, 0x3fu, &out);
    CHECK(out.result == DR_MODEL_OBSERVE_OK && out.position_mask == 0x3fu);
    for (i = 0u; i < 6u; ++i)
    {
        CHECK(out.position_rad[i] == 0.0f);
        CHECK(fabsf(out.model_compensation_nm[i] -
            urdf_cases[0].expected[i] * (9.81f/9.80665f)) < 0.00002f);
    }
    /* Exercise actual native->model->backend chain against independent
     * potential-energy references with the live-corrected J4/J6 signs. */
    for (n = 0u; n < sizeof(urdf_cases)/sizeof(urdf_cases[0]); ++n)
    {
        arm_vec3_t g;
        for (i = 0u; i < 3u; ++i) g.v[i] = urdf_cases[n].g[i];
        DrArmModel_InitForBaseGravity(DrModelConfig_Get(), &g);
        for (i = 0u; i < 6u; ++i)
        {
            const dr_joint_adapter_config_t *cfg = DrMechanicalUserConfig_Get((uint8_t)i);
            native[i].angle_deg = cfg->zero_deg + urdf_cases[n].q[i] * signs[i] * 57.295779513f;
        }
        DrModelObserver_Compute(native, 0x3fu, &out);
        CHECK(out.result == DR_MODEL_OBSERVE_OK);
        for (i = 0u; i < 6u; ++i)
        {
            CHECK(fabsf(out.position_rad[i] - urdf_cases[n].q[i]) < 1e-6f);
            CHECK(fabsf(out.model_compensation_nm[i] - urdf_cases[n].expected[i]) < 0.00002f);
        }
    }
    baseline = out;
    native[5].angle_deg += 720.0f;
    DrModelObserver_Compute(native, 0x3fu, &out);
    CHECK(out.result == DR_MODEL_OBSERVE_OK);
    CHECK(fabsf(out.position_rad[5]-baseline.position_rad[5]-12.566370614f) < 0.00001f);
    for (i = 0u; i < 6u; ++i)
        CHECK(fabsf(out.model_compensation_nm[i]-baseline.model_compensation_nm[i]) < 0.00002f);
    DrModelObserver_Compute(native, 0x3eu, &out);
    CHECK(out.result == DR_MODEL_OBSERVE_STALE && out.position_mask == 0u);
    DrModelObserver_Compute(NULL, 0x3fu, &out);
    CHECK(out.result == DR_MODEL_OBSERVE_INVALID);
    native[4].angle_deg = NAN;
    DrModelObserver_Compute(native, 0x3fu, &out);
    CHECK(out.result == DR_MODEL_OBSERVE_INVALID);
    native[4].angle_deg = 1.0f;
    DrArmModel_Init(NULL);
    DrModelObserver_Compute(native, 0x3fu, &out);
    CHECK(out.result == DR_MODEL_OBSERVE_BACKEND);
    DrArmModel_InitForBaseGravity(DrModelConfig_Get(), NULL);
    CHECK(DrArmModel_IsParametersReady() == 0u);
    {
        arm_vec3_t g = {{0,0,NAN}};
        DrArmModel_InitForBaseGravity(DrModelConfig_Get(), &g);
        CHECK(DrArmModel_IsParametersReady() == 0u);
        g.v[2] = FLT_MAX;
        DrArmModel_InitForBaseGravity(DrModelConfig_Get(), &g);
        CHECK(DrArmModel_IsParametersReady() == 0u);
        g.v[2] = 0.0f;
        DrArmModel_InitForBaseGravity(DrModelConfig_Get(), &g);
        CHECK(DrArmModel_IsParametersReady() == 0u);
    }
    s.timestamp_ms = 1100u; s.model_observer = baseline;
    s.model_compute_us = s.model_compute_max_us = 4294967295u;
    s.telemetry_stack_free_bytes = 4294967295u;
    s.model_timing_valid = 1u;
    length = DrTelemetry_Format(&s, &uart, buffer, sizeof(buffer));
    CHECK(length > 0u && length < sizeof(buffer));
    CHECK(strstr(buffer, "model163") != NULL && strstr(buffer, "output=OFF") != NULL);
    CHECK(strstr(buffer, "values_ok=1") != NULL && strstr(buffer, "torque_ready=0") != NULL);
    s.model_observer.position_rad[2] = NAN;
    length = DrTelemetry_Format(&s, &uart, buffer, sizeof(buffer));
    CHECK(length > 0u && strstr(buffer, "values_ok=0") != NULL);
    CHECK(strstr(buffer, "compensation_mNm") == NULL);
    CHECK(DrTelemetry_Format(&s, &uart, buffer, 20u) == 0u);
    printf("Mapped observer: 97 independent potential-gradient cases; no motor calls; packet %zu B\n", length);
    return failures == 0u ? 0 : 1;
}

