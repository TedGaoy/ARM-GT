#include "bsp_can.h"
#include "bsp_uart.h"
#include "dr_arm_diagnostics_snapshot.h"
#include "dr_arm_model.h"
#include "dr_gravity_backend.h"
#include "dr_gravity_controller.h"
#include "dr_joint_adapter.h"
#include "dr_motor.h"
#include "dr_motor_service.h"
#include "dr_protocol.h"
#include "dr_runtime_user_config.h"
#include "dr_setup_policy.h"
#include "dr_telemetry_format.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(x) do{if(!(x)){printf("FAIL %s:%d: %s\n",__FILE__,__LINE__,#x);++failures;}}while(0)

static bsp_can_ring_t fake_rx;
static bsp_can_stats_t fake_stats;
static uint32_t fake_tx_count, fake_read_count;
bsp_can_result_t BspCan_Init(void){return BSP_CAN_OK;}
bsp_can_result_t BspCan_Send(const bsp_can_frame_t *f)
{
    if(f==NULL)return BSP_CAN_INVALID_ARGUMENT;
    if((f->id & DR_CAN_CMD_MASK)==DR_CMD_READ_PROPERTY)++fake_read_count;
    ++fake_tx_count;++fake_stats.tx_enqueued;return BSP_CAN_OK;
}
uint8_t BspCan_Pop(bsp_can_frame_t *f)
{uint8_t r=BspCanRing_Pop(&fake_rx,f);fake_stats.rx_depth=BspCanRing_Count(&fake_rx);return r;}
void BspCan_PollErrors(void){}
void BspCan_CancelPending(void){}
void BspCan_GetStats(bsp_can_stats_t *s){if(s!=NULL)*s=fake_stats;}
void FakeCan_Reset(void){BspCanRing_Init(&fake_rx);memset(&fake_stats,0,sizeof(fake_stats));fake_tx_count=0u;fake_read_count=0u;}
uint8_t FakeCan_Inject(const bsp_can_frame_t *f)
{uint8_t r=BspCanRing_Push(&fake_rx,f);if(r)++fake_stats.rx_frames;else ++fake_stats.rx_overflow;return r;}
uint32_t FakeCan_TxCount(void){return fake_tx_count;}

static void put_f32(uint8_t *p,float v){uint32_t r;memcpy(&r,&v,4);p[0]=(uint8_t)r;p[1]=(uint8_t)(r>>8);p[2]=(uint8_t)(r>>16);p[3]=(uint8_t)(r>>24);}
static void put_i16(uint8_t *p,int16_t v){uint16_t r;memcpy(&r,&v,2);p[0]=(uint8_t)r;p[1]=(uint8_t)(r>>8);}

static void test_protocol(void)
{
    dr_can_frame_t frame; dr_state_feedback_t state; uint16_t id; uint8_t node,cmd;
    CHECK(DrProtocol_ComposeStandardId(6u,0x1eu,&id)==DR_PROTO_OK);
    CHECK(id==0x0deu);
    CHECK(DrProtocol_ParseStandardId(id,&node,&cmd)==DR_PROTO_OK&&node==6u&&cmd==0x1eu);
    CHECK(DrProtocol_EncodeSetStateFeedbackIntervalMs(1u,2u,&frame)==DR_PROTO_OK);
    CHECK(frame.standard_id==0x3fu&&frame.data[0]==0x1au&&frame.data[1]==0x79u&&frame.data[4]==2u);
    frame.standard_id=0x3eu;frame.dlc=8u;put_f32(&frame.data[0],12.5f);put_i16(&frame.data[4],-123);put_i16(&frame.data[6],45);
    CHECK(DrProtocol_DecodeStateFeedbackPayload(&frame,&state)==DR_PROTO_OK);
    CHECK(fabsf(state.angle_deg-12.5f)<0.001f&&fabsf(state.speed_rpm+1.23f)<0.001f&&fabsf(state.torque_nm-0.45f)<0.001f);
    frame.dlc=7u;CHECK(DrProtocol_DecodeStateFeedbackPayload(&frame,&state)==DR_PROTO_ERR_DLC);
}

static void test_ring(void)
{
    bsp_can_ring_t ring; bsp_can_frame_t in={0},out; uint32_t i;
    BspCanRing_Init(&ring);
    for(i=0u;i<64u;++i){in.id=i;CHECK(BspCanRing_Push(&ring,&in)==1u);}
    CHECK(BspCanRing_Count(&ring)==64u&&BspCanRing_Push(&ring,&in)==0u);
    for(i=0u;i<32u;++i){CHECK(BspCanRing_Pop(&ring,&out)==1u&&out.id==i);}
    for(i=64u;i<96u;++i){in.id=i;CHECK(BspCanRing_Push(&ring,&in)==1u);}
    for(i=32u;i<96u;++i){CHECK(BspCanRing_Pop(&ring,&out)==1u&&out.id==i);}
    CHECK(BspCanRing_Pop(&ring,&out)==0u);
}

static void test_setup_policy(void)
{
    uint8_t retry=0u,valid[6]={1,0,1,0,1,0},states[6]={
        DR_SETUP_POLICY_DONE,DR_SETUP_POLICY_UNVERIFIED,DR_SETUP_POLICY_DONE,
        DR_SETUP_POLICY_UNVERIFIED,DR_SETUP_POLICY_DONE,DR_SETUP_POLICY_UNVERIFIED};
    CHECK(DrSetupPolicy_InStartupDelay(0xfffffff0u,0xffffffe0u,20u)==1u);
    CHECK(DrSetupPolicy_InStartupDelay(4u,0xfffffff0u,20u)==0u);
    CHECK(DrSetupPolicy_StateFromPeriodic(DR_SETUP_POLICY_UNVERIFIED,1u)==DR_SETUP_POLICY_DONE);
    CHECK(DrSetupPolicy_StateAfterVerify(DR_SETUP_POLICY_VERIFY_WAIT,0u,3u,0u,&retry)==DR_SETUP_POLICY_VERIFY_WAIT);
    CHECK(DrSetupPolicy_StateAfterVerify(DR_SETUP_POLICY_VERIFY_WAIT,0u,3u,1u,&retry)==DR_SETUP_POLICY_ENABLE_FEEDBACK && retry==1u);
    CHECK(DrSetupPolicy_StateAfterVerify(DR_SETUP_POLICY_VERIFY_WAIT,3u,3u,1u,&retry)==DR_SETUP_POLICY_UNVERIFIED);
    CHECK(DrSetupPolicy_ComputeMissingMask(valid,6u)==0x2au);
    CHECK(DrSetupPolicy_RoundSettled(states,6u)==1u);
}

static void test_motor_feedback_disambiguation_and_wrap(void)
{
    dr_motor_t motor;
    dr_parameter_response_t response;
    bsp_can_frame_t frame={0};
    FakeCan_Reset();
    DrMotor_Init(&motor,1u);
    CHECK(DrMotor_SendReadFeedbackEnable(&motor)==1u);
    frame.id=((uint32_t)1u<<5)|DR_CMD_READ_PROPERTY;
    frame.dlc=8u;
    put_f32(&frame.data[0],-25.0f);put_i16(&frame.data[4],42);put_i16(&frame.data[6],-17);
    DrMotor_HandleFrame(&motor,&frame,0xffffffefu);
    CHECK(motor.feedback_valid==1u&&motor.feedback_count==1u);
    CHECK(fabsf(motor.angle_deg+25.0f)<0.001f && motor.read_pending==1u);
    CHECK(DrMotor_TakeResponse(&motor,&response)==0u);
    memset(frame.data,0,sizeof(frame.data));
    frame.data[0]=0xf1u;frame.data[1]=0x55u;
    frame.data[2]=(uint8_t)DR_PARAM_TYPE_UINT32;frame.data[3]=0u;
    frame.data[4]=1u;
    DrMotor_HandleFrame(&motor,&frame,0xfffffff0u);
    CHECK(motor.feedback_valid==1u&&motor.feedback_count==1u && motor.angle_deg==-25.0f);
    CHECK(DrMotor_TakeResponse(&motor,&response)==1u);
    CHECK(response.key_echo==DR_PARAM_KEY_STATE_FEEDBACK_ENABLE&&response.value_u32==1u);

    /* A delayed echo cannot overwrite the current joint sample. */
    DrMotor_HandleFrame(&motor,&frame,0xfffffff1u);
    CHECK(motor.feedback_count==1u && motor.last_feedback_ms==0xffffffefu);
    put_f32(&frame.data[0],2.0f);put_i16(&frame.data[4],0);put_i16(&frame.data[6],0);
    DrMotor_HandleFrame(&motor,&frame,0xfffffff0u);
    CHECK(motor.feedback_valid==1u&&motor.feedback_count==2u);
    CHECK(DrMotor_FeedbackAge(&motor,0xffffffefu)==0u);
    CHECK(DrMotor_IsOnline(&motor,4u,20u)==1u);
    CHECK(DrMotor_IsOnline(&motor,5u,20u)==0u);
    CHECK(DrMotor_ReadProperty(&motor,DR_PARAM_KEY_ANGLE_MIN,DR_PARAM_TYPE_FLOAT32)==BSP_CAN_OK);
    /* Periodic frames continue while waiting for a particular property. */
    DrMotor_HandleFrame(&motor,&frame,6u);
    CHECK(motor.feedback_count==3u && motor.read_pending==1u);
    frame.data[0]=(uint8_t)(DR_PARAM_KEY_ANGLE_MIN & 0xffu);
    frame.data[1]=(uint8_t)(DR_PARAM_KEY_ANGLE_MIN>>8);
    frame.data[2]=frame.data[3]=0u;put_f32(&frame.data[4],-180.0f);
    DrMotor_HandleFrame(&motor,&frame,7u);
    CHECK(DrMotor_TakeResponse(&motor,&response)==1u && response.value_f32==-180.0f);
    DrMotor_HandleFrame(&motor,&frame,8u);
    CHECK(motor.feedback_count==3u && motor.last_feedback_ms==6u);
    /* Manufacturer p.5 zero-prefix vector is accepted only in an isolated
     * parameter interval, never by treating read_pending as feedback type. */
    motor.parameter_only=1u;
    CHECK(DrMotor_ReadProperty(&motor,DR_PARAM_KEY_ANGLE_MIN,DR_PARAM_TYPE_FLOAT32)==BSP_CAN_OK);
    memset(frame.data,0,4u);put_f32(&frame.data[4],-180.0f);
    DrMotor_HandleFrame(&motor,&frame,9u);
    CHECK(DrMotor_TakeResponse(&motor,&response)==1u && response.value_f32==-180.0f);
    CHECK(response.key_echo==0u && response.type_echo==0u && motor.no_echo_replies==1u);
    DrMotor_HandleFrame(&motor,&frame,10u); /* Late untagged frame has no feedback effect. */
    CHECK(motor.feedback_count==3u && motor.last_feedback_ms==6u);
    motor.parameter_only=0u;
    memset(frame.data,0,sizeof(frame.data)); /* Real zero angle/speed/torque. */
    DrMotor_HandleFrame(&motor,&frame,11u);
    CHECK(motor.angle_deg==0.0f && motor.feedback_count==4u && motor.last_feedback_ms==11u);
}

static arm_mat3_t identity(void){arm_mat3_t m={{{1,0,0},{0,1,0},{0,0,1}}};return m;}
static void test_model_and_controller(void)
{
    dr_arm_model_parameters_t m={0}; float q[6]={0},load[6],comp[6]; uint8_t i;
    dr_gravity_controller_t c; dr_gravity_controller_config_t cfg={0};
    dr_gravity_controller_input_t in={0}; dr_gravity_controller_output_t out;
    m.base_rotation=identity();m.gravity_world_m_s2.v[1]=-9.81f;
    for(i=0u;i<6u;++i){m.link[i].parent_rotation=identity();m.link[i].axis_local.v[2]=1.0f;}
    m.link[0].mass_kg=1.0f;m.link[0].com_local_m.v[0]=1.0f;
    CHECK(DrGravityBackend_Compute(&m,q,load,comp)==DR_GRAVITY_BACKEND_OK);
    CHECK(fabsf(load[0]+9.81f)<0.01f&&fabsf(comp[0]-9.81f)<0.01f);
    DrArmModel_Init(NULL);CHECK(DrArmModel_ComputeGravityTorque(q,comp)==DR_ARM_MODEL_NOT_READY);
    DrGravityController_Init(&c);CHECK(DrGravityController_Update(&c,&cfg,&in,&out)==0u&&out.state==DR_GRAVITY_FAULTED);
    DrGravityController_Init(&c);cfg.configured=1u;cfg.scale=1.0f;cfg.ramp_in_ms=10u;cfg.ramp_out_ms=10u;
    for(i=0u;i<6u;++i){cfg.active_limit_nm[i]=1.0f;cfg.continuous_limit_nm[i]=2.0f;cfg.slew_nm_s[i]=100.0f;in.compensation_nm[i]=0.5f;}
    in.enable=1u;in.ready=1u;in.dt_s=0.002f;
    CHECK(DrGravityController_Update(&c,&cfg,&in,&out)==1u&&out.state==DR_GRAVITY_RAMP_IN&&out.ownership_active==1u);
}

static void test_adapter_and_telemetry(void)
{
    dr_joint_adapter_config_t cfg={0};dr_native_feedback_t n={1,2,3};dr_joint_feedback_t j;
    dr_arm_diagnostics_snapshot_t s={0};bsp_uart_stats_t u={0};char buffer[768];size_t length;uint8_t i;
    CHECK(DrJointAdapter_FeedbackToSi(&cfg,&n,&j)==DR_ADAPTER_NOT_CONFIGURED);
    s.seq=1u;s.control_mode=0u;s.joint[0].can_id=1u;
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u&&length<sizeof(buffer)&&strstr(buffer,"mode=DISABLED")!=NULL&&strstr(buffer,"mdeg=NA")!=NULL);
#if SELF_CTRL_POSE_CAPTURE != 0
    CHECK(strstr(buffer,"SC2 capture")!=NULL && DR_FEEDBACK_TIMEOUT_MS==60u);
#endif
    s.joint[0].valid=1u;s.joint[0].angle_deg=NAN;
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));CHECK(length>0u&&strstr(buffer,"J1 id=1 on=0 v=0")!=NULL);
    for(i=0u;i<6u;++i)
    {
        s.joint[i].can_id=(uint8_t)(i+1u);s.joint[i].online=1u;s.joint[i].valid=1u;
        s.joint[i].angle_deg=180.0f;s.joint[i].speed_rpm=-999.99f;s.joint[i].torque_nm=999.99f;
    }
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));CHECK(length>0u&&length<sizeof(buffer));
    s.control_mode=DR_ARM_CTRL_STANDBY_HOLD_WAIT;
    s.seq=s.timestamp_ms=s.missed_deadlines=UINT32_MAX;
    s.can.tx_requests=s.can.tx_enqueued=s.can.tx_completed=s.can.tx_failed=UINT32_MAX;
    s.can.tx_busy=s.can.tx_error=s.can.rx_overflow=u.errors=UINT32_MAX;
    for(i=0u;i<6u;++i)
    {
        s.joint[i].feedback_age_ms=UINT32_MAX-3u;
        s.joint[i].angle_deg=-7999.0f;s.joint[i].speed_rpm=-327.68f;s.joint[i].torque_nm=-327.68f;
    }
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u && length<sizeof(buffer) && strstr(buffer,"J6 id=6")!=NULL);
    s.control_mode=DR_ARM_CTRL_STANDBY_PAIR;
    s.active_axis_mask=0x06u;
    s.pair_target_deg[0]=-7999.0f;s.pair_target_deg[1]=7999.0f;
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u && length<sizeof(buffer) && strstr(buffer,"J6 id=6")!=NULL);
    CHECK(strstr(buffer,"mode=STBY_J23")!=NULL && strstr(buffer,"goal=-7999000")!=NULL);
    s.control_mode=DR_ARM_CTRL_STANDBY_RETURN;s.active_axis_mask=0x39u;
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u && length<sizeof(buffer) && strstr(buffer,"mode=STBY_J1456")!=NULL);
    CHECK(strstr(buffer,"axes=39")!=NULL && strstr(buffer,"J6 id=6")!=NULL);
    CHECK(DrTelemetry_Format(&s,&u,buffer,64u)==0u);
    s.control_mode = DR_ARM_CTRL_STANDBY_ABORT;
    s.standby_abort = (dr_standby_abort_snapshot_t){.reason=DR_STANDBY_REASON_SPEED,
        .timestamp_ms=3552u,.can_id=2u,.active_can_id=2u,.speed_rpm=-5.12f,.feedback_age_ms=2u};
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u && length<sizeof(buffer));
    CHECK(strstr(buffer,"reason=SPEED joint=2 active=2 at_ms=3552 age_ms=2")!=NULL);
    CHECK(strstr(buffer,"speed_mrpm=-5120")!=NULL);
    CHECK(strstr(buffer,"J1 id=")==NULL);
    s.seq=UINT32_MAX;s.timestamp_ms=UINT32_MAX;s.cycle_count=UINT32_MAX;s.missed_deadlines=UINT32_MAX;
    s.can.rx_frames=UINT32_MAX;s.can.rx_overflow=UINT32_MAX;s.can.tx_busy=UINT32_MAX;
    u.busy=UINT32_MAX;u.errors=UINT32_MAX;
    s.standby_abort.timestamp_ms=UINT32_MAX;s.standby_abort.feedback_age_ms=UINT32_MAX;
    s.standby_abort.reason=DR_STANDBY_REASON_SEGMENT_TIMEOUT;
    s.standby_abort.angle_deg=-7999.0f;s.standby_abort.target_deg=7999.0f;s.standby_abort.speed_rpm=-327.68f;
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u && length<sizeof(buffer));
    s.standby_abort.angle_deg=NAN;
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u && strstr(buffer,"values_ok=0")!=NULL);
    s.standby_abort.angle_deg=0.0f;s.standby_abort.can_id=0u;
    s.standby_abort.reason=DR_STANDBY_REASON_SEND;
    s.stop_axis_mask=0x06u;s.stop_can_ok_mask=0x06u;
    length=DrTelemetry_Format(&s,&u,buffer,sizeof(buffer));
    CHECK(length>0u && strstr(buffer,"values_ok=0")!=NULL && strstr(buffer,"stop_axes=06 stop_ok=06")!=NULL);
}

static void inject_feedback(uint8_t node,float angle,uint32_t timestamp)
{
    bsp_can_frame_t f={0};f.id=((uint32_t)node<<5)|0x1eu;f.dlc=8u;f.rx_ms=timestamp;put_f32(&f.data[0],angle);put_i16(&f.data[4],100);put_i16(&f.data[6],20);CHECK(FakeCan_Inject(&f)==1u);
}

static void test_service_and_motion_gate(void)
{
    dr_motor_service_status_t status;dr_motor_native_state_t state;uint8_t i;uint32_t now;
    FakeCan_Reset();CHECK(DrMotorService_Init()==DR_MOTOR_SERVICE_OK);
    DrMotorService_Update(100u);CHECK(FakeCan_TxCount()==0u);
    DrMotorService_Update(2099u);CHECK(FakeCan_TxCount()==0u);
    DrMotorService_Update(2100u);
    DrMotorService_Update(2110u);
    CHECK(FakeCan_TxCount()>0u);
    for(now=2120u;now<3500u;now+=10u)DrMotorService_Update(now);
    DrMotorService_GetStatus(3500u,&status);
    CHECK(status.setup_done_mask==0u && status.setup_unverified_mask==0x3fu && fake_read_count==0u);
    for(i=1u;i<=6u;++i)inject_feedback(i,(float)i,3497u);
    DrMotorService_Update(3500u);DrMotorService_GetStatus(3500u,&status);
    CHECK(status.valid_mask==0x3fu&&status.online_mask==0x3fu&&status.setup_done_mask==0x3fu);
    CHECK(DrMotorService_GetNativeState(DR_MOTOR_SLOT_J1,3500u,&state)==DR_MOTOR_SERVICE_OK&&state.angle_deg==1.0f);
    CHECK(state.feedback_age_ms==3u);
    inject_feedback(1u,7.0f,3501u);
    DrMotorService_Update(3502u+DR_FEEDBACK_TIMEOUT_MS);
    CHECK(DrMotorService_GetNativeState(DR_MOTOR_SLOT_J1,3502u+DR_FEEDBACK_TIMEOUT_MS,&state)==DR_MOTOR_SERVICE_OK &&
          state.angle_deg==7.0f && state.feedback_age_ms==DR_FEEDBACK_TIMEOUT_MS+1u && state.online==0u);
    CHECK(DrMotorService_GetExpectedCanId((dr_motor_service_slot_t)-1)==0u);
    CHECK(DrMotorService_GetNativeState((dr_motor_service_slot_t)-1,3532u,&state)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(DrMotorService_SendPosition(0u,1.0f)==DR_MOTOR_SERVICE_OUTPUT_DISABLED);
    CHECK(DrMotorService_SendSpeed(0u,1.0f)==DR_MOTOR_SERVICE_OUTPUT_DISABLED);
    CHECK(DrMotorService_SendTorque(0u,1.0f)==DR_MOTOR_SERVICE_OUTPUT_DISABLED);
    CHECK(DrMotorService_SetRunMode(0u,1u)==DR_MOTOR_SERVICE_OUTPUT_DISABLED);
}

int DrUrdfGravityTest(void);

int main(void)
{
    failures += DrUrdfGravityTest();
    test_protocol();test_ring();test_setup_policy();test_motor_feedback_disambiguation_and_wrap();test_model_and_controller();
    test_adapter_and_telemetry();test_service_and_motion_gate();
    if(failures==0){puts("Self_Ctrl host tests PASS");return 0;}
    printf("Self_Ctrl host tests FAIL: %d\n",failures);return 1;
}
