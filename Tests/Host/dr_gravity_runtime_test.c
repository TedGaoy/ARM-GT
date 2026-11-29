#include "dr_gravity_runtime.h"
#include "dr_arm_diagnostics_snapshot.h"
#include "dr_motor_service.h"
#include "dr_protocol.h"
#include "dr_motor.h"
#include "dr_mechanical_user_config.h"
#include "dr_gravity_control_user_config.h"
#include "dr_model_config.h"
#include "dr_alignment_generated.h"
#include "dr_telemetry_format.h"
#include "dr_gravity_trial_config.h"
#include "dr_teach_runtime.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CAPACITY 16384u
static unsigned failures, count, pending_count, cancelled;
static bsp_can_frame_t frames[CAPACITY], pending[2];
static uint32_t times[CAPACITY], now_ms;
static bsp_can_stats_t can;
static dr_arm_diagnostics_snapshot_t state;
static dr_gravity_target_t target;
static uint8_t refresh, feedback, defer, one_at_a_time, wire_fail;
static uint8_t follow_position=1u, teach_gate_fixture;
static bsp_can_result_t send_result;
static float angles[6];
static float speeds[6];
static uint8_t uart_bytes[128];
static unsigned uart_read,uart_write;
uint8_t BspUart_ReadByte(uint8_t *byte)
{ if(uart_read==uart_write)return 0;*byte=uart_bytes[uart_read++];return 1; }
static const float goals[6] = {STANDBY_ANGLES};
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"%d: %s\n",__LINE__,#x); ++failures; } } while (0)

static float f32(const uint8_t *p) { float v; memcpy(&v,p,4); return v; }
static int16_t i16(const uint8_t *p) { int16_t v; memcpy(&v,p,2); return v; }
static unsigned cmd(const bsp_can_frame_t *f) { return f->id & 31u; }
bsp_can_result_t BspCan_Init(void) { return BSP_CAN_OK; }
uint8_t BspCan_Pop(bsp_can_frame_t *f) { (void)f;return 0u; }
void BspCan_PollErrors(void) {}
void BspCan_GetStats(bsp_can_stats_t *s) { *s=can; }
void BspCan_CancelPending(void)
{
    if (pending_count != 0u) ++cancelled;
    can.tx_cancelled+=pending_count;can.tx_failed+=pending_count;
    pending_count=0u;can.tx_in_flight=0u;
}
static bsp_can_result_t send(const bsp_can_frame_t *a,const bsp_can_frame_t *b)
{
    unsigned i,n=b!=NULL?2u:1u;
    can.tx_requests+=n;
    if (send_result!=BSP_CAN_OK)
    {
        if (send_result==BSP_CAN_BUSY)++can.tx_busy;else ++can.tx_error;
        return send_result;
    }
    CHECK(pending_count==0u);
    if (pending_count!=0u)return BSP_CAN_BUSY;
    CHECK(count+n<CAPACITY);
    if(count+n>=CAPACITY)return BSP_CAN_ERROR;
    for(i=0u;i<n;++i)
    {
        const bsp_can_frame_t *f=i==0u?a:b;
        frames[count]=*f;times[count++]=now_ms;pending[i]=*f;
    }
    pending_count=n;can.tx_enqueued+=n;can.tx_in_flight=1u;
    return BSP_CAN_OK;
}
bsp_can_result_t BspCan_Send(const bsp_can_frame_t *f) {return send(f,NULL);}
bsp_can_result_t BspCan_SendPair(const bsp_can_frame_t *a,const bsp_can_frame_t *b) {return send(a,b);}
void DrGravityTarget_Publish(const dr_gravity_target_t *t) {target=*t;}
uint8_t DrGravityTarget_Read(dr_gravity_target_t *t) {*t=target;return refresh!=2u;}

static void tick(uint32_t now)
{
    unsigned i;
    now_ms=now;
    if(pending_count!=0u && defer==0u)
    {
        unsigned n=one_at_a_time!=0u?1u:pending_count;
        for(i=0u;i<n;++i)
        {
            const bsp_can_frame_t *f=&pending[i];
            const unsigned slot=(f->id>>5)-1u;
            if(wire_fail!=0u)
            {
                ++can.tx_failed;can.first_fail_id=f->id;--wire_fail;
            }
            else
            {
                ++can.tx_completed;
                if(cmd(f)==DR_CMD_SET_ANGLE_FEEDFORWARD && follow_position)angles[slot]=f32(f->data);
            }
        }
        pending_count-=n;
        if(pending_count!=0u)pending[0]=pending[1];
        can.tx_in_flight=pending_count!=0u;
    }
    if(refresh==1u)
    {
        dr_native_feedback_t native[6];
        for(i=0u;i<6u;++i)native[i]=(dr_native_feedback_t){angles[i],speeds[i],0.0f};
        DrModelObserver_Compute(native,feedback,&target.observation);
        target.source_ms=now;
    }
    else if(refresh==3u)target.source_ms=now; /* Frozen model fixture, fresh publication. */
    state.timestamp_ms=now;
    state.valid_mask=0x3fu;state.online_mask=feedback;state.setup_done_mask=0x3fu;
    state.model_ready=1u;state.torque_ready=1u;state.can=can;
    for(i=0u;i<6u;++i)state.joint[i]=(dr_motor_native_state_t){
        .can_id=(uint8_t)(i+1u),.valid=1u,.online=(feedback>>i)&1u,
        .angle_deg=angles[i],.speed_rpm=speeds[i],.torque_nm=0.0f
    };
    DrTeachRuntime_Update(&state);
    DrGravityRuntime_Update(&state);
}
static void reset(uint32_t now)
{
    const arm_vec3_t gravity=DR_MODEL_BASE_GRAVITY;
    unsigned i;
    can=(bsp_can_stats_t){0};state=(dr_arm_diagnostics_snapshot_t){0};
    target=(dr_gravity_target_t){0};
    count=pending_count=cancelled=0u;refresh=1u;feedback=0x3fu;
    defer=one_at_a_time=wire_fail=0u;send_result=BSP_CAN_OK;
    for(i=0u;i<6u;++i){angles[i]=goals[i];speeds[i]=0.0f;}
    CHECK(DrMotorService_Init()==DR_MOTOR_SERVICE_OK);
    DrMotorService_SetMotionOwner(DR_MOTION_OWNER_POSITION);
    DrArmModel_InitForBaseGravity(DrModelConfig_Get(),&gravity);
    DrGravityRuntime_Init();
    state.control_mode=DR_ARM_CTRL_STANDBY_HOLD;
    tick(now);
}
static void advance(uint32_t begin,uint32_t end)
{
    uint32_t dt;
    for(dt=0u;dt<=end-begin;dt+=2u)tick(begin+dt);
}
static void active(void)
{
    reset(0u);advance(2u,3700u);
    CHECK(state.gravity.state==DR_GC_ACTIVE);
    CHECK(state.gravity.can_torque_mask==0x3fu);
    CHECK(state.gravity.fault_reason==DR_GC_REASON_NONE);
}
static void test_enter(void)
{
    const float gains[6]=DR_GC_GRAVITY_GAINS;
    unsigned i,j,first=CAPACITY;
    float last_position[6]={0},first_torque[6]={0};
    uint8_t torque_seen=0u;
    active();
    CHECK(DrGravityRuntime_Engaged()!=0u);
    CHECK(state.control_mode==DR_ARM_CTRL_GRAVITY_ACTIVE && state.position_hold_mask==0u);
    for(i=0u;i<count;++i)
    {
        j=(frames[i].id>>5)-1u;
        CHECK(j<6u);
        if(cmd(&frames[i])==DR_CMD_SET_ANGLE_FEEDFORWARD)
        {
            CHECK(first==CAPACITY);
            CHECK(fabsf(f32(frames[i].data)-goals[j])<0.001f);
            last_position[j]=(float)i16(frames[i].data+6)*0.01f;
        }
        if(cmd(&frames[i])==DR_CMD_SET_TORQUE)
        {
            if(first==CAPACITY){first=i;CHECK(times[i]>=3480u);}
            if((torque_seen&(1u<<j))==0u)first_torque[j]=f32(frames[i].data);
            torque_seen|=(uint8_t)(1u<<j);
            CHECK(frames[i].data[4]==0u && frames[i].data[5]==0u &&
                  frames[i].data[6]==1u && frames[i].data[7]==0u);
        }
    }
    CHECK(torque_seen==0x3fu && first<CAPACITY);
    for(i=0u;i<6u;++i)CHECK(fabsf(first_torque[i]-last_position[i])<0.0101f);
    CHECK((frames[0].id>>5)==2u && (frames[1].id>>5)==3u && times[0]==times[1]);
    CHECK(state.gravity.cycles_completed>50u);
    CHECK(state.gravity.cycles_completed<=state.gravity.cycles_requested);
    CHECK(DrMotorService_SendStandbyPoints(6u,now_ms,goals,goals)==DR_MOTOR_SERVICE_WRONG_OWNER);
    CHECK(DrMotorService_SendTorque(0u,NAN)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    {
        const dr_joint_adapter_config_t *cfg=DrMechanicalUserConfig_Get(3u);
        float native=7.0f;
        CHECK(DrJointAdapter_TorqueToNative(cfg,0.123f,&native)==DR_ADAPTER_OK && native==0.123f);
        CHECK(DrJointAdapter_TorqueToNative(cfg,NAN,&native)==DR_ADAPTER_NON_FINITE && native==0.123f);
    }
    advance(3702u,5000u);
    for(i=0u;i<6u;++i)
        CHECK(fabsf(state.gravity.command_native_nm[i]-
              gains[i]*target.observation.model_compensation_nm[i]*DrMechanicalUserConfig_Get((uint8_t)i)->torque_direction)<0.01f);
}
static void test_exit(void)
{
    unsigned before,i;
    active();angles[0]+=7.0f;angles[1]+=3.0f;angles[2]-=2.0f;
    before=count;
    DrGravityRuntime_Request(0u);
    advance(3702u,5200u);
    CHECK(state.gravity.state==DR_GC_HOLD && state.gravity.can_torque_mask==0u);
    CHECK(state.gravity.exit_reason==DR_GC_REASON_REQUEST && state.position_hold_mask==0x3fu);
    for(i=before;i<count;++i)
    {
        CHECK(cmd(&frames[i])==DR_CMD_SET_ANGLE_FEEDFORWARD);
        if((frames[i].id>>5)==1u)CHECK(fabsf(f32(frames[i].data)-goals[0]-7.0f)<0.001f);
    }
    for(i=0u;i<6u;++i)CHECK(state.gravity.command_native_nm[i]==0.0f);
    before=count;advance(5202u,6000u);CHECK(count==before);
    DrGravityRuntime_Request(1u);advance(6002u,9700u);
    CHECK(state.gravity.state==DR_GC_ACTIVE && state.gravity.fault_reason==DR_GC_REASON_NONE);
}
static void test_feedback(void)
{
    active();feedback=0u;advance(3702u,5100u);
    CHECK(state.gravity.state==DR_GC_CAPTURE && state.gravity.can_torque_mask==0x3fu);
    CHECK(state.control_mode==DR_ARM_CTRL_GRAVITY_EXIT && state.position_hold_mask==0u);
    CHECK(state.gravity.exit_reason==DR_GC_REASON_FEEDBACK && state.gravity.fault_reason==DR_GC_REASON_NONE);
    feedback=0x3fu;advance(5102u,5200u);
    CHECK(state.gravity.state==DR_GC_HOLD && state.position_hold_mask==0x3fu);
}
static void test_model(void)
{
    active();refresh=0u;advance(3702u,5300u);
    CHECK(state.gravity.state==DR_GC_HOLD && state.gravity.exit_reason==DR_GC_REASON_MODEL);
    CHECK(state.gravity.fault_reason==DR_GC_REASON_NONE);
    refresh=1u;advance(5302u,9000u);CHECK(state.gravity.state==DR_GC_ACTIVE);
}
static void test_busy(void)
{
    reset(0u);advance(2u,1998u);
    send_result=BSP_CAN_BUSY;advance(2000u,3000u);
    CHECK(count==0u && state.gravity.state==DR_GC_PRELOAD);
    CHECK(state.gravity.cycles_requested==1u && state.gravity.cycles_completed==0u);
    send_result=BSP_CAN_OK;advance(3002u,4700u);
    CHECK(state.gravity.state==DR_GC_ACTIVE && state.gravity.fault_reason==DR_GC_REASON_NONE);
}
static void test_partial(void)
{
    reset(0u);one_at_a_time=1u;advance(2u,3700u);
    CHECK(state.gravity.state==DR_GC_ACTIVE && can.tx_failed==0u);
    CHECK(state.gravity.cycles_completed>50u);
}
static void fault_checks(void)
{
    dr_gc_reason_t reason=state.gravity.fault_reason;
    uint32_t at=state.gravity.fault_ms;
    unsigned i,start=count;
    advance(now_ms+2u,now_ms+1000u);
    CHECK(state.gravity.state==DR_GC_FAULT && state.gravity.fault_reason==reason && state.gravity.fault_ms==at);
    CHECK(state.gravity.stop_sent_mask==0x3fu && state.gravity.stop_failed_mask==0u);
    for(i=start;i<count;++i)CHECK(cmd(&frames[i])==DR_CMD_SYSTEM);
    DrGravityRuntime_Request(0u);DrGravityRuntime_Request(1u);
    advance(now_ms+2u,now_ms+50u);
    CHECK(state.gravity.state==DR_GC_FAULT);
}
static void test_failure(void)
{
    active();wire_fail=1u;advance(3702u,3730u);
    CHECK(state.gravity.state==DR_GC_FAULT && state.gravity.fault_reason==DR_GC_REASON_SEND);
    fault_checks();
}
static void test_number(void)
{
    active();angles[3]=NAN;tick(3702u);
    CHECK(state.gravity.state==DR_GC_FAULT && state.gravity.fault_reason==DR_GC_REASON_NUMBER);
    CHECK(state.gravity.fault_joint==4u);
    angles[3]=goals[3];fault_checks();
}
static void test_cancel(void)
{
    active();defer=1u;advance(3702u,3720u);
    CHECK(pending_count!=0u);DrGravityRuntime_Request(0u);tick(3722u);
    CHECK(cancelled!=0u && state.gravity.state==DR_GC_EXIT);
    defer=0u;advance(3724u,5100u);
    CHECK(state.gravity.state==DR_GC_HOLD && state.gravity.fault_reason==DR_GC_REASON_NONE);
}
static void test_timeout(void)
{
    active();defer=1u;advance(3702u,9800u);
    CHECK(state.gravity.state==DR_GC_FAULT && state.gravity.fault_reason==DR_GC_REASON_SEND);
    CHECK(cancelled!=0u);defer=0u;fault_checks();
}
static void test_wrap(void)
{
    const uint32_t start=0xfffff800u;
    reset(start);advance(start+2u,start+3700u);
    CHECK(state.gravity.state==DR_GC_ACTIVE && state.gravity.fault_reason==DR_GC_REASON_NONE);
}
static void test_encoding(void)
{
    dr_can_frame_t f,save;
    float angles6[6]={0},torques[6]={0};
    reset(0u);
    CHECK(DrProtocol_EncodeTorqueDirect(3u,-0.5f,&f)==DR_PROTO_OK);
    CHECK(f.standard_id==0x7du && f32(f.data)==-0.5f && f.data[4]==0u && f.data[6]==1u);
    save=f;
    CHECK(DrProtocol_EncodeTorqueDirect(0u,0,&f)==DR_PROTO_ERR_NODE_ID);
    CHECK(DrProtocol_EncodeTorqueDirect(64u,0,&f)==DR_PROTO_ERR_NODE_ID);
    CHECK(DrProtocol_EncodeTorqueDirect(1u,INFINITY,&f)==DR_PROTO_ERR_NOT_FINITE);
    CHECK(memcmp(&save,&f,sizeof(f))==0);
    CHECK(DrProtocol_EncodePositionTorque(2u,163.0f,-0.5f,&f)==DR_PROTO_OK);
    CHECK(f.standard_id==0x5bu && f32(f.data)==163.0f && i16(f.data+6)==-50);
    CHECK(DrProtocol_EncodePositionTorque(2u,0,NAN,&f)==DR_PROTO_ERR_NOT_FINITE);
    CHECK(DrProtocol_EncodePositionTorque(2u,0,400.0f,&f)==DR_PROTO_ERR_VALUE_RANGE);
    CHECK(DrMotorService_SendGravityPoints(6u,0u,angles6,torques)==DR_MOTOR_SERVICE_WRONG_OWNER);
    DrMotorService_SetMotionOwner(DR_MOTION_OWNER_GRAVITY);
    torques[5]=NAN;
    CHECK(DrMotorService_SendGravityPoints(6u,0u,angles6,torques)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(count==0u);torques[5]=0.0f;torques[2]=2.0f;
    CHECK(DrMotorService_SendGravityPoints(6u,0u,angles6,torques)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    torques[2]=0.0f;
    CHECK(DrMotorService_SendGravityPoints(7u,0u,angles6,torques)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(DrMotorService_SendGravityPoints(2u,0u,angles6,torques)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(count==0u);
}
static void test_wait(void)
{
    reset(0u);refresh=2u;advance(2u,5000u);
    CHECK(DrGravityRuntime_Engaged()==0u && count==0u);
    refresh=1u;advance(5002u,8700u);CHECK(state.gravity.state==DR_GC_ACTIVE);
}
static void test_format(void)
{
    bsp_uart_stats_t uart={0};
    char b[768];
    size_t n;
    active();state.timestamp_ms=4000u;
    n=DrTelemetry_Format(&state,&uart,b,sizeof(b));
    CHECK(n>0u && strstr(b,"teach3")!=NULL && strstr(b,"native_mNm=")!=NULL);
    CHECK(strstr(b,"gain=")!=NULL);
    state.seq=state.timestamp_ms=4294967000u;
    state.can.tx_requests=state.can.tx_enqueued=state.can.tx_completed=4294967295u;
    state.can.tx_busy=state.can.tx_error=state.can.rx_overflow=4294967295u;
    state.gravity.state=DR_GC_FAULT;state.gravity.fault_ms=4294967295u;
    state.gravity.cycles_requested=state.gravity.cycles_completed=4294967295u;
    state.model_compute_us=state.model_compute_max_us=4294967295u;
    n=DrTelemetry_Format(&state,&uart,b,sizeof(b));
    CHECK(n>0u && n<sizeof(b) && strstr(b,"GC state=")!=NULL);
    CHECK(DrTelemetry_Format(&state,&uart,b,32u)==0u);
    state.control_mode=DR_ARM_CTRL_GRAVITY_FAULT;
    n=DrTelemetry_FormatPose(&state,b,sizeof(b));
    CHECK(n>0u && n<240u && strstr(b,"P3 seq=")!=NULL && strstr(b,"mode=GC_FAULT")!=NULL);
    CHECK(strstr(b,"mdeg=")!=NULL);
    CHECK(DrTelemetry_FormatPose(&state,b,32u)==0u);
    state.joint[5].angle_deg=NAN;
    CHECK(DrTelemetry_FormatPose(&state,b,sizeof(b))==0u);
    state.joint[5].angle_deg=0.0f;state.joint[5].can_id=1u;
    CHECK(DrTelemetry_FormatPose(&state,b,sizeof(b))==0u);
}
static void test_damping(void)
{
    float previous[6];
    unsigned i;
    active();advance(3702u,5000u);
    memcpy(previous,state.gravity.command_native_nm,sizeof(previous));
    for(i=0u;i<6u;++i)speeds[i]=(i&1u)!=0u?-2.0f:2.0f;
    advance(5002u,5800u);
    CHECK(state.gravity.state==DR_GC_ACTIVE);
    for(i=0u;i<6u;++i)
        CHECK((state.gravity.command_native_nm[i]-previous[i])*speeds[i]<0.0f);
}
static void test_stop_busy(void)
{
    active();send_result=BSP_CAN_BUSY;angles[4]=NAN;tick(3702u);angles[4]=goals[4];
    advance(3704u,5000u);
    CHECK(state.gravity.stop_sent_mask==0u && state.gravity.stop_failed_mask==0u);
    send_result=BSP_CAN_OK;fault_checks();
}
static void test_preload_exit(void)
{
    unsigned i;
    reset(0u);advance(2u,2300u);CHECK(state.gravity.state==DR_GC_PRELOAD);
    DrGravityRuntime_Request(0u);advance(2302u,3700u);
    CHECK(state.gravity.state==DR_GC_HOLD);
    for(i=0u;i<count;++i)CHECK(cmd(&frames[i])==DR_CMD_SET_ANGLE_FEEDFORWARD);
}
static void test_model_number(void)
{
    active();refresh=0u;target.observation.model_compensation_nm[2]=NAN;
    advance(3702u,3730u);
    CHECK(state.gravity.state==DR_GC_FAULT && state.gravity.fault_reason==DR_GC_REASON_NUMBER);
    CHECK(state.gravity.fault_joint==3u && state.gravity.fault_field==4u);
    fault_checks();
}
static void test_busoff(void)
{
    active();can.bus_off=1u;tick(3702u);can.bus_off=0u;
    CHECK(state.gravity.state==DR_GC_FAULT && state.gravity.fault_reason==DR_GC_REASON_BUS_OFF);
    fault_checks();
}
static void test_gain_transform(void)
{
    const float gains[6]=DR_GC_GRAVITY_GAINS;
    const float viscous[6]=DR_GC_DAMPING;
    const float model[6]={.05f,-.3f,.4f,.02f,-.08f,.02f};
    unsigned i;
    active();advance(3702u,5000u);refresh=3u;
    for(i=0u;i<6u;++i){target.observation.model_compensation_nm[i]=model[i];speeds[i]=(i&1u)?-2.0f:2.0f;}
    advance(5002u,7500u);
    CHECK(state.gravity.state==DR_GC_ACTIVE && state.gravity.clamp_mask==0u);
    for(i=0u;i<6u;++i)
    {
        const float expected=gains[i]*model[i]-viscous[i]*speeds[i]*0.104719755f;
        CHECK(fabsf(state.gravity.command_native_nm[i]-expected)<0.0001f);
        CHECK(state.gravity.gravity_gain[i]==gains[i]);
        CHECK(state.gravity.model_nm[i]==model[i]);
        target.observation.model_compensation_nm[i]=speeds[i]=0.0f;
    }
    advance(7502u,10000u);
    for(i=0u;i<6u;++i)CHECK(fabsf(state.gravity.command_native_nm[i])<0.00001f); /* No fixed bias. */
}

static void test_identity(void)
{
    active();state.joint[2].can_id=99u;DrGravityRuntime_Update(&state);
    CHECK(state.gravity.state==DR_GC_FAULT && state.gravity.fault_reason==DR_GC_REASON_CONFIG);
    CHECK(state.gravity.fault_joint==3u);fault_checks();
}
static void test_teach_position(void)
{
    unsigned i,begin;float q[6];
    active();CHECK(!DrGravityRuntime_PositionReady());CHECK(!DrGravityRuntime_Position(goals));
    DrGravityRuntime_Request(0);advance(3702,5200);CHECK(DrGravityRuntime_PositionReady());
    memcpy(q,goals,sizeof(q));q[3]+=.2f;begin=count;
    CHECK(DrGravityRuntime_Position(q));CHECK(!DrGravityRuntime_PositionReady());
    advance(5202,5260);CHECK(DrGravityRuntime_PositionReady());
    for(i=begin;i<count;++i) {CHECK(cmd(&frames[i])==DR_CMD_SET_ANGLE_FEEDFORWARD);CHECK(i16(frames[i].data+6)==0);}
    CHECK(fabsf(angles[3]-q[3])<.001f);
    q[0]=NAN;CHECK(!DrGravityRuntime_Position(q));
    DrGravityRuntime_StopPosition(&state);advance(5262,5320);CHECK(DrGravityRuntime_PositionReady());
    DrGravityRuntime_Request(1);advance(5322,9200);CHECK(state.gravity.state==DR_GC_ACTIVE);
}
static void teach_frame(uint8_t op,uint16_t index,uint32_t time,float delta)
{
    uint8_t b[38]={0x54,0x52,0,0,17,0,0,0};uint16_t crc=0xffffu;unsigned i,j;
    b[2]=op;b[3]=index==1u?1u:0u;b[6]=(uint8_t)index;b[7]=(uint8_t)(index>>8);
    if(teach_gate_fixture)b[3]=index==1u?2u:(index==2u?1u:0u);
    for(i=0;i<4u;++i)b[8+i]=(uint8_t)(time>>(i*8u));
    for(i=0;i<6u;++i) {
        int32_t q=(int32_t)((goals[i]+(i==3u?delta:0.0f))*1000.0f);
        for(j=0;j<4u;++j)b[12+4*i+j]=(uint8_t)((uint32_t)q>>(8u*j));
    }
    for(i=0;i<36u;++i) {crc^=(uint16_t)b[i]<<8;for(j=0;j<8u;++j)crc=(uint16_t)((crc&0x8000u)?((uint32_t)crc<<1)^0x1021u:(uint32_t)crc<<1);}
    b[36]=(uint8_t)crc;b[37]=(uint8_t)(crc>>8);
    if(uart_read==uart_write)uart_read=uart_write=0;
    CHECK(uart_write+38u<=sizeof(uart_bytes));memcpy(uart_bytes+uart_write,b,38);uart_write+=38;
}
static void test_teach_runtime(void)
{
    unsigned begin,i;
    active();teach_frame(1,0,0,0);advance(3702,5300);
    CHECK(state.teach.state==DR_TEACH_READY);CHECK(DrGravityRuntime_PositionReady());
    begin=count;teach_frame(2,0,0,0);teach_frame(2,1,100,.2f);tick(5302);
    CHECK(state.teach.accepted==1);teach_frame(3,0,0,0);advance(5304,5700);
    CHECK(state.teach.state==DR_TEACH_HOLD);CHECK(fabsf(angles[3]-goals[3]-.2f)<.002f);
    for(i=begin;i<count;++i)CHECK(cmd(&frames[i])==DR_CMD_SET_ANGLE_FEEDFORWARD);
    teach_frame(5,0,0,0);advance(5702,9800);CHECK(state.gravity.state==DR_GC_ACTIVE);
    CHECK(state.teach.state==DR_TEACH_IDLE);
}
static void test_teach_start_gate(void)
{
    active();teach_gate_fixture=1u;follow_position=0u;
    teach_frame(1,0,0,0);advance(3702,5300);
    teach_frame(2,0,0,0);teach_frame(2,1,100,10);tick(5302);
    teach_frame(2,2,200,20);teach_frame(3,0,0,0);advance(5304,6500);
    CHECK(state.teach.state==DR_TEACH_AT_START && state.teach.ms==100);
    CHECK(fabsf(angles[3]-goals[3])<.001f); /* Requests sent, feedback still at B. */
    angles[3]=goals[3]+10;tick(6502);CHECK(state.teach.state==DR_TEACH_RUN);
    follow_position=1u;advance(6504,7000);CHECK(state.teach.state==DR_TEACH_HOLD);
    CHECK(fabsf(angles[3]-goals[3]-20)<.001f);
}
int main(int argc,char **argv)
{
    const int test=argc>1?atoi(argv[1]):0;
    switch(test) {
    case 0:test_enter();break;case 1:test_exit();break;case 2:test_feedback();break;
    case 3:test_model();break;case 4:test_busy();break;case 5:test_partial();break;
    case 6:test_failure();break;case 7:test_number();break;case 8:test_cancel();break;
    case 9:test_timeout();break;case 10:test_wrap();break;case 11:test_encoding();break;
    case 12:test_wait();break;case 13:test_format();break;case 14:test_damping();break;
    case 15:test_stop_busy();break;case 16:test_preload_exit();break;
    case 17:test_model_number();break;case 18:test_busoff();break;case 20:test_gain_transform();break;case 21:test_teach_position();break;case 22:test_teach_runtime();break;case 23:test_teach_start_gate();break;default:test_identity();break;
    }
    return failures==0u?0:1;
}

