/* Host-only test bridge: calls actual production math and generated mapping.
 * This file is not part of the firmware or the desktop viewer runtime. */
#include "dr_gravity_backend.h"
#include "dr_model_config.h"
#include "dr_mechanical_user_config.h"
#include "dr_joint_adapter.h"
#include <stddef.h>
#include <math.h>
#include "dr_telemetry_format.h"

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

EXPORT int SC_Gravity(const float q[6], const float gravity[3], float out[6])
{
    dr_arm_model_parameters_t model;
    arm_vec3_t g;
    float load[6];
    size_t i;
    for (i = 0; i < 3; ++i) g.v[i] = gravity[i];
    if (DrModelConfig_BuildForBaseGravity(&g, &model) == 0u) return -1;
    return (int)DrGravityBackend_Compute(&model, q, load, out);
}

EXPORT int SC_Map(const float native[6], float q[6], float signs[6])
{
    size_t i;
    for (i = 0; i < 6; ++i)
    {
        dr_native_feedback_t raw = {0};
        dr_joint_feedback_t joint;
        const dr_joint_adapter_config_t *cfg = DrMechanicalUserConfig_Get((uint8_t)i);
        raw.angle_deg = native[i];
        if (DrJointAdapter_FeedbackToSi(cfg, &raw, &joint) != DR_ADAPTER_OK) return -1;
        q[i] = joint.position_rad;
        if (DrJointAdapter_TorqueToNative(cfg, 1.0f, &signs[i]) != DR_ADAPTER_OK) return -2;
    }
    return 0;
}

EXPORT size_t SC_Pose(const float native[6], char *out, size_t capacity)
{
    dr_arm_diagnostics_snapshot_t snapshot = {0};
    uint8_t i;
    snapshot.seq=100u;snapshot.timestamp_ms=200u;
    snapshot.control_mode=DR_ARM_CTRL_GRAVITY_FAULT;
    snapshot.online_mask=snapshot.valid_mask=snapshot.setup_done_mask=0x3fu;
    for(i=0u;i<6u;++i)
    {
        snapshot.joint[i].can_id=(uint8_t)(i+1u);
        snapshot.joint[i].valid=1u;
        snapshot.joint[i].angle_deg=native[i];
        snapshot.joint[i].feedback_age_ms=2u;
    }
    return DrTelemetry_FormatPose(&snapshot,out,capacity);
}

EXPORT size_t SC_Limits(const float lo[2], const float hi[2], char *out, size_t capacity)
{
    dr_arm_diagnostics_snapshot_t snapshot = {0};
    bsp_uart_stats_t uart = {0};
    uint8_t i;
    snapshot.seq=200u;snapshot.timestamp_ms=440u;
    snapshot.online_mask=snapshot.valid_mask=snapshot.setup_done_mask=0x3fu;
    for(i=0u;i<2u;++i)
    {
        snapshot.j12_range[i].state=1u;
        snapshot.j12_range[i].phase=6u;
        snapshot.j12_range[i].config_enabled=1u;
        snapshot.j12_range[i].write_mask=0x36u;
        snapshot.j12_range[i].min_deg=lo[i];
        snapshot.j12_range[i].max_deg=hi[i];
    }
    return DrTelemetry_Format(&snapshot,&uart,out,capacity);
}

#if SELF_CTRL_STATIC_CALIBRATION != 0
EXPORT size_t SC_Static(char *out,size_t capacity,uint32_t info_packet)
{
    const float angles[6]={167.653f,173.0f,104.799f,76.384f,67.05f,-108.0f};
    const float gravity[6]={0.0f,0.1f,-0.5f,0.006f,0.092f,0.0f};
    dr_arm_diagnostics_snapshot_t s={0};
    bsp_uart_stats_t uart={0};
    uint8_t i;
    s.seq=4200u;s.timestamp_ms=info_packet?8000u:8400u;
    s.online_mask=s.valid_mask=s.setup_done_mask=0x3fu;
    s.control_mode=DR_ARM_CTRL_STANDBY_HOLD;s.model_observer.result=DR_MODEL_OBSERVE_OK;
    s.static_cal=(dr_static_cal_status_t){.phase=DR_SC_SAMPLE,.pose=2u,.direction=-1,.window=3u,.done_window=2u,.completed=2u,
        .nominal_deg={173.0f,104.799f,67.05f}};
    if(info_packet)s.static_cal.phase=DR_SC_HOME;
    for(i=0u;i<6u;++i)
    {
        s.joint[i]=(dr_motor_native_state_t){.can_id=(uint8_t)(i+1u),.valid=1u,.online=1u,
            .angle_deg=angles[i],.torque_nm=gravity[i],.feedback_age_ms=2u};
        s.model_observer.model_compensation_nm[i]=gravity[i];
    }
    for(i=0u;i<3u;++i)s.motor_info[i]=(dr_motor_info_t){.can_id=(uint8_t)(i==0u?2u:i==1u?3u:5u),
        .state=1u,.valid_mask=15u,.values={10.0f,0.1f,20.0f,INFINITY}};
    return DrTelemetry_Format(&s,&uart,out,capacity);
}
#endif
