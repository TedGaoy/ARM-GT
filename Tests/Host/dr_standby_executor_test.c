#include "dr_standby_executor.h"
#include "dr_protocol.h"
#include "dr_standby_limits.h"
#include "self_ctrl_app_config.h"
#include "dr_telemetry_format.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Full return plus eight probe legs are retained only by the Host trace. */
#if SELF_CTRL_STATIC_CALIBRATION != 0
#define FAKE_TX_CAPACITY 65536u
static int static_scenario;
#else
#define FAKE_TX_CAPACITY 16384u
#endif
static int failures;
static bsp_can_stats_t can;
static bsp_can_frame_t pending_frames[2], tx[FAKE_TX_CAPACITY];
static uint8_t pending_count, complete_one;
static bsp_can_frame_t parameter_reply;
static uint8_t parameter_ready;
static unsigned cancelled;
static int range_scenario;
static uint8_t j6_stream=1u, late_reply;
static uint8_t j12_stream[2]={1u,1u};
static uint8_t extra_stream[6]={1u,1u,1u,1u,1u,1u};
static float j12_properties[2][6]={{1,-179,179,0,-180,180},{1,-179,179,0,-180,180}};
static unsigned j12_reads[2];
static int j12_scenario=-1;
static uint32_t tx_ms[FAKE_TX_CAPACITY], rx_ms;
static unsigned tx_count;
static uint8_t rx_next, rx_ready, defer_tx, fail_wire;
static uint8_t fail_position_id;
static bsp_can_result_t send_result;
static float angle[6], driver_target[6];
static int16_t speed_raw[6];
static int16_t driver_speed_raw[6];
static uint8_t driver_active[6];
static const float goal[6]={STANDBY_ANGLES};
static dr_arm_diagnostics_snapshot_t snapshot;
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"%d: %s\n",__LINE__,#x); ++failures; } } while(0)

static float frame_angle(const bsp_can_frame_t *f)
{
    uint32_t bits=(uint32_t)f->data[0]|((uint32_t)f->data[1]<<8)|
        ((uint32_t)f->data[2]<<16)|((uint32_t)f->data[3]<<24);
    float result;memcpy(&result,&bits,4u);return result;
}
static unsigned raw16(const uint8_t *p) {return (unsigned)p[0]|((unsigned)p[1]<<8);}
static int range_key(unsigned key)
{
    static const unsigned keys[]={31201u,31202u,31203u,38006u,38004u,38005u};
    unsigned i;
    for(i=0u;i<6u;++i)if(key==keys[i])return (int)i;
    return -1;
}

bsp_can_result_t BspCan_Init(void) {return BSP_CAN_OK;}

static bsp_can_result_t fake_send(const bsp_can_frame_t *first,const bsp_can_frame_t *second)
{
    const bsp_can_frame_t *frames[2]={first,second};
    uint8_t count=second!=NULL?2u:1u,i;
    can.tx_requests+=count;
    if(send_result!=BSP_CAN_OK)
    {
        if(send_result==BSP_CAN_BUSY)++can.tx_busy;else ++can.tx_error;
        return send_result;
    }
    for(i=0u;i<count;++i)
        if((frames[i]->id&DR_CAN_CMD_MASK)==DR_CMD_SET_ANGLE_FEEDFORWARD &&
           (frames[i]->id>>5)==fail_position_id)
        {++can.tx_error;return BSP_CAN_ERROR;}
    if(j12_scenario==4 && (first->id>>5)==1u &&
       (first->id&31u)==DR_CMD_WRITE_PROPERTY && raw16(first->data)==31202u)
        return BSP_CAN_ERROR;
    CHECK(can.tx_in_flight==0u);
    if(tx_count+count>FAKE_TX_CAPACITY){CHECK(0);return BSP_CAN_ERROR;}
    for(i=0u;i<count;++i)
    {
        tx[tx_count]=*frames[i];tx_ms[tx_count++]=rx_ms;
        pending_frames[i]=*frames[i];
    }
    pending_count=count;can.tx_in_flight=1u;can.tx_enqueued+=count;
    return BSP_CAN_OK;
}
bsp_can_result_t BspCan_Send(const bsp_can_frame_t *f){return fake_send(f,NULL);}
bsp_can_result_t BspCan_SendPair(const bsp_can_frame_t *a,const bsp_can_frame_t *b){return fake_send(a,b);}

uint8_t BspCan_Pop(bsp_can_frame_t *f)
{
    uint32_t bits;
    uint8_t i;
    while(rx_next<6u && (extra_stream[rx_next]==0u || (rx_next<2u && j12_stream[rx_next]==0u) ||
          (rx_next==5u && j6_stream==0u)))++rx_next;
    if(rx_next==6u && parameter_ready!=0u)
    { *f=parameter_reply; parameter_ready=0u; return 1u; }
    if(rx_ready==0u||rx_next==6u)return 0u;
    *f=(bsp_can_frame_t){.id=(((uint32_t)rx_next+1u)<<5)|DR_CMD_STATE_FEEDBACK,.dlc=8u,.rx_ms=rx_ms};
    memcpy(&bits,&angle[rx_next],4u);
    for(i=0u;i<4u;++i)f->data[i]=(uint8_t)(bits>>(8u*i));
    f->data[4]=(uint8_t)(uint16_t)speed_raw[rx_next];
    f->data[5]=(uint8_t)((uint16_t)speed_raw[rx_next]>>8);
    ++rx_next;return 1u;
}
void BspCan_PollErrors(void) {}
void BspCan_CancelPending(void)
{
    if(can.tx_in_flight!=0u)
    {can.tx_failed+=pending_count;can.tx_cancelled+=pending_count;++cancelled;}
    can.tx_in_flight=pending_count=0u;
}
void BspCan_GetStats(bsp_can_stats_t *s) {*s=can;}

static void tick(uint32_t now)
{
    dr_motor_service_status_t status;
    uint8_t i;
    rx_ms=now;rx_next=0u;

    if(can.tx_in_flight!=0u && defer_tx==0u)
    {
        uint8_t count=complete_one!=0u?1u:pending_count;
        uint8_t k;
        for(k=0u;k<count;++k)
        {
            const bsp_can_frame_t *frame=&pending_frames[k];
            const uint8_t slot=(uint8_t)((frame->id>>5)-1u);
            const uint8_t cmd=(uint8_t)(frame->id&DR_CAN_CMD_MASK);
            if(j12_scenario==5 && slot==0u && cmd==DR_CMD_WRITE_PROPERTY && raw16(frame->data)==31202u)
                fail_wire=1u;
            if(fail_wire!=0u){++can.tx_failed;fail_wire=0u;}
            else
            {
                ++can.tx_completed;
                if(slot==5u && cmd==DR_CMD_WRITE_PROPERTY && raw16(frame->data)==DR_PARAM_KEY_STATE_FEEDBACK_ENABLE)
                {
                    if(range_scenario!=10)j6_stream=frame->data[4];
                    if(range_scenario==11 && frame->data[4]!=0u)j6_stream=0u;
                }
                if(slot==5u && cmd==DR_CMD_READ_PROPERTY)
                {
                    const unsigned key=raw16(frame->data);
                    float value=(key==DR_PARAM_KEY_ANGLE_MIN || key==DR_PARAM_KEY_RUNTIME_ANGLE_MIN)?-180.0f:180.0f;
                    uint32_t flag=range_scenario!=0 && range_scenario!=14 ? 1u:0u;
                    /* Replay the limits and no-echo layout read on this arm. */
                    if(range_scenario==13 && key==DR_PARAM_KEY_ANGLE_MIN)value=-179.0f;
                    if(range_scenario==13 && key==DR_PARAM_KEY_ANGLE_MAX)value=179.0f;
                    if(range_scenario==13 && key==DR_PARAM_KEY_RUNTIME_ANGLE_LIMIT_ENABLE)flag=0u;
                    if(range_scenario==2 && key==DR_PARAM_KEY_RUNTIME_ANGLE_MIN)value=-120.0f;
                    if(range_scenario==2 && key==DR_PARAM_KEY_RUNTIME_ANGLE_MAX)value=120.0f;
                    if(range_scenario==4 && key==DR_PARAM_KEY_ANGLE_MIN)value=NAN;
                    if(range_scenario==5 && key==DR_PARAM_KEY_RUNTIME_ANGLE_MIN)value=200.0f;
                    if(range_scenario==5 && key==DR_PARAM_KEY_RUNTIME_ANGLE_MAX)value=300.0f;
                    if(range_scenario==7)flag=2u;
                    parameter_reply=*frame;parameter_reply.rx_ms=now;
                    if(raw16(&frame->data[2])==DR_PARAM_TYPE_FLOAT32)memcpy(&parameter_reply.data[4],&value,4u);
                    else memcpy(&parameter_reply.data[4],&flag,4u);
                    if(range_scenario==8)
                    {
                        parameter_reply.data[0]=(uint8_t)(DR_PARAM_KEY_RUNTIME_ANGLE_LIMIT_ENABLE & 0xffu);
                        parameter_reply.data[1]=(uint8_t)(DR_PARAM_KEY_RUNTIME_ANGLE_LIMIT_ENABLE>>8);
                    }
                    if(range_scenario==9 || range_scenario==12 || range_scenario==13 || range_scenario==14)
                        memset(parameter_reply.data,0,4u);
                    parameter_ready=range_scenario!=3?1u:0u;
                    if(range_scenario==12 && key==DR_PARAM_KEY_RUNTIME_ANGLE_MAX)
                    {parameter_ready=0u;late_reply=1u;}
                }
                if(slot<2u && cmd==DR_CMD_WRITE_PROPERTY)
                {
                    const unsigned key=raw16(frame->data);
                    const int index=range_key(key);
                    if(key==DR_PARAM_KEY_STATE_FEEDBACK_ENABLE)
                    {
                        j12_stream[slot]=frame->data[4];
                        if(j12_scenario==9 && slot==0u && frame->data[4]!=0u)j12_stream[slot]=0u;
                    }
                    else if(index>=0)
                    {
                        if(index==0 || index==3)j12_properties[slot][index]=(float)frame->data[4];
                        else memcpy(&j12_properties[slot][index],&frame->data[4],4u);
                    }
                }
                if(slot>=2u && slot!=5u && cmd==DR_CMD_WRITE_PROPERTY && raw16(frame->data)==22001u)
                    extra_stream[slot]=frame->data[4];
                if(slot<2u && cmd==DR_CMD_READ_PROPERTY && range_key(raw16(frame->data))>=0)
                {
                    const int index=range_key(raw16(frame->data));
                    CHECK(index>=0);
                    ++j12_reads[slot];
                    if(index>=0)
                    {
                        float value=j12_properties[slot][index];
                        uint32_t flag=(uint32_t)j12_properties[slot][index];
                        if(((j12_scenario==3 && slot==0u) || (j12_scenario==14 && slot==1u)) &&
                           j12_reads[slot]>6u && index==2)value-=1.0f;
                        if(j12_scenario==7 && slot==0u && index==1)value=NAN;
                        parameter_reply=*frame;parameter_reply.rx_ms=now;
                        if(index==0 || index==3)memcpy(&parameter_reply.data[4],&flag,4u);
                        else memcpy(&parameter_reply.data[4],&value,4u);
                        if(j12_scenario==10)memset(parameter_reply.data,0,4u);
                        parameter_ready=1u;
                        if((j12_scenario==6 && slot==0u) ||
                           (j12_scenario==12 && slot==0u && j12_reads[slot]>6u))parameter_ready=0u;
                    }
                }
#if SELF_CTRL_STATIC_CALIBRATION != 0
                if(cmd==DR_CMD_READ_PROPERTY && range_key(raw16(frame->data))<0)
                {
                    const unsigned key=raw16(frame->data);
                    float value=key==31204u?10.0f:key==33104u?0.1f:key==33105u?20.0f:INFINITY;
                    CHECK(slot==1u || slot==2u || slot==4u);
                    CHECK(key==31204u || key==33104u || key==33105u || key==33107u);
                    if(static_scenario==2 && slot==1u && key==33104u)value=-1.0f;
                    parameter_reply=*frame;parameter_reply.rx_ms=now;
                    memset(parameter_reply.data,0,4u);
                    memcpy(&parameter_reply.data[4],&value,4u);
                    parameter_ready=!(static_scenario==1 && slot==1u && key==33104u);
                }
#endif
                if(slot<6u && cmd==DR_CMD_SET_ANGLE_FEEDFORWARD)
                {
                    driver_target[slot]=frame_angle(frame);
                    driver_speed_raw[slot]=(int16_t)(uint16_t)raw16(&frame->data[4]);
                    driver_active[slot]=1u;
                }
                if(slot<6u && cmd==DR_CMD_SYSTEM){driver_active[slot]=0u;speed_raw[slot]=0;}
            }
        }
        pending_count=(uint8_t)(pending_count-count);
        if(pending_count!=0u)pending_frames[0]=pending_frames[1];
        can.tx_in_flight=pending_count!=0u;
    }
    if(late_reply!=0u && snapshot.j6_range.phase==3u)
    {parameter_reply.rx_ms=now;parameter_ready=1u;late_reply=0u;}
    DrMotorService_Update(now);DrMotorService_GetStatus(now,&status);
    snapshot.timestamp_ms=now;snapshot.online_mask=status.online_mask;
    snapshot.valid_mask=status.valid_mask;snapshot.setup_done_mask=status.setup_done_mask;
    snapshot.can=status.can;
    for(i=0u;i<6u;++i)(void)DrMotorService_GetNativeState((dr_motor_service_slot_t)i,now,&snapshot.joint[i]);
    DrStandbyExecutor_Update(&snapshot);
}
static void reset(float offset)
{
    uint8_t i;
    uint32_t now;
    can=(bsp_can_stats_t){0};snapshot=(dr_arm_diagnostics_snapshot_t){0};
    tx_count=0u;rx_ready=1u;defer_tx=fail_wire=fail_position_id=0u;send_result=BSP_CAN_OK;
    pending_count=complete_one=0u;
    parameter_ready=0u;cancelled=0u;j6_stream=1u;late_reply=0u;
    memset(driver_active,0,sizeof(driver_active));
    for(i=0u;i<6u;++i){angle[i]=goal[i]+offset;speed_raw[i]=driver_speed_raw[i]=0;}
    DrStandbyExecutor_Init(0u);
    for(now=0u;now<=2900u;now+=2u)tick(now);
    CHECK(snapshot.j6_range.state==1u && snapshot.j6_range.limited==0u);
    tx_count=0u;
}

static void start_pair(void)
{
    reset(20.0f);tick(2999u);
    CHECK(tx_count==0u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_WAIT);
    tick(3000u);
    CHECK(tx_count==2u && tx[0].id==0x5bu && tx[1].id==0x7bu && tx_ms[0]==tx_ms[1]);
    CHECK(snapshot.active_axis_mask==0x06u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR);
    CHECK(frame_angle(&tx[0])==angle[1] && frame_angle(&tx[1])==angle[2]);
    tick(3002u);
}
static unsigned count_command(uint8_t id,uint8_t cmd)
{
    unsigned i,n=0u;
    for(i=0u;i<tx_count;++i)if(tx[i].id==(((uint32_t)id<<5)|cmd))++n;
    return n;
}

static void test_encoding_and_guards(void)
{
    const uint8_t example[]={0,0,0x16,0xc3,0xe8,3,0xf4,1};
    const uint8_t stop[]={6,0,0,0,0,0,0,0};
    dr_can_frame_t f;
    CHECK(DrProtocol_EncodeAngleTrapezoid(1u,-150.0f,10.0f,5.0f,&f)==DR_PROTO_OK);
    CHECK(f.standard_id==0x3au && memcmp(f.data,example,8u)==0);
    CHECK(DrProtocol_EncodeAngleTrapezoid(1u,NAN,2.5f,2.5f,&f)==DR_PROTO_ERR_NOT_FINITE);
    CHECK(DrProtocol_EncodeAngleTrapezoid(0u,0,2.5f,2.5f,&f)==DR_PROTO_ERR_NODE_ID);
    CHECK(DrProtocol_EncodeEStop(3u,&f)==DR_PROTO_OK && f.standard_id==0x68u && memcmp(f.data,stop,8u)==0);
    reset(0.0f);
    DrMotorService_SetMotionOwner(DR_MOTION_OWNER_NONE);
    CHECK(DrMotorService_SendStandbySegment(DR_MOTOR_SLOT_J2,2900u,goal[1],25.0f/6.0f,2.5f)==DR_MOTOR_SERVICE_WRONG_OWNER);
    DrMotorService_SetMotionOwner(DR_MOTION_OWNER_POSITION);
    CHECK(DrMotorService_SendStandbySegment(DR_MOTOR_SLOT_J2,2900u,goal[1],25.01f/6.0f,2.5f)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(DrMotorService_SendStandbySegment(DR_MOTOR_SLOT_J2,2900u,goal[1]+6.01f,25.0f/6.0f,2.5f)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(DrMotorService_SendTorque(0u,1.0f)==DR_MOTOR_SERVICE_OUTPUT_DISABLED);
}


static void test_position_point_encoding(void)
{
    const uint8_t expected[]={0,0,0x16,0xc3,0x60,0xfe,0,0};
    dr_can_frame_t f;
    float points[6]={0},speeds[6]={0};
    CHECK(DrProtocol_EncodePositionPoint(1u,-150.0f,-4.16f,&f)==DR_PROTO_OK);
    CHECK(f.standard_id==0x3bu && memcmp(f.data,expected,8u)==0);
    CHECK(DrProtocol_EncodePositionPoint(1u,0.0f,NAN,&f)==DR_PROTO_ERR_NOT_FINITE);
    CHECK(DrProtocol_EncodePositionPoint(1u,0.0f,328.0f,&f)==DR_PROTO_ERR_VALUE_RANGE);
    reset(0.0f);speeds[2]=NAN;
    CHECK(DrMotorService_SendStandbyPoints(0x06u,2900u,points,speeds)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(tx_count==0u);
    speeds[2]=0.0f;
    CHECK(DrMotorService_SendStandbyPoints(0x07u,2900u,points,speeds)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    speeds[2]=25.01f/6.0f;
    CHECK(DrMotorService_SendStandbyPoints(0x06u,2900u,points,speeds)==DR_MOTOR_SERVICE_INVALID_ARGUMENT);
    CHECK(tx_count==0u);
}

static void test_pair_stream_and_no_intermediate_settle(void)
{
    uint32_t now;
    unsigned j;
    start_pair();
    for(now=3004u;now<=4000u;now+=2u)tick(now); /* Feedback deliberately stays behind. */
    CHECK(tx_count>100u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR);
    for(j=2u;j+1u<tx_count;j+=2u)
    {
        CHECK(tx[j].id==0x5bu && tx[j+1u].id==0x7bu && tx_ms[j]==tx_ms[j+1u]);
        CHECK(tx_ms[j]-tx_ms[j-2u]==10u);
        CHECK(frame_angle(&tx[j])<frame_angle(&tx[j-2u]));
        CHECK((int16_t)(uint16_t)raw16(&tx[j].data[4])<0);
        CHECK(abs((int16_t)(uint16_t)raw16(&tx[j].data[4]))<=416);
        CHECK(tx[j].data[6]==0u && tx[j].data[7]==0u);
    }
    /* No 6-degree segment travel test is misused as a following-error gate. */
    angle[1]+=7.01f;tick(4002u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_NONE);
}

static void test_busy_prevalidation_and_shared_cursor(void)
{
    unsigned before;
    reset(20.0f);send_result=BSP_CAN_BUSY;tick(3000u);tick(3002u);
    CHECK(tx_count==0u && snapshot.standby_abort.reason==DR_STANDBY_REASON_NONE);
    send_result=BSP_CAN_OK;tick(3004u);
    CHECK(tx_count==2u && tx_ms[0]==3004u && tx_ms[1]==3004u);
    CHECK(frame_angle(&tx[0])==angle[1] && frame_angle(&tx[1])==angle[2]);
    complete_one=1u;tick(3006u);defer_tx=1u;
    before=tx_count;tick(3020u);
    CHECK(tx_count==before && snapshot.standby_abort.reason==DR_STANDBY_REASON_NONE);
    complete_one=0u;defer_tx=0u;send_result=BSP_CAN_BUSY;tick(3022u);
    CHECK(tx_count==before);
    send_result=BSP_CAN_OK;tick(3100u);
    CHECK(tx_count==before+2u);
    CHECK(fabsf(frame_angle(&tx[before])-angle[1])<0.001f); /* Only the 10-ms point, no catch-up. */
    CHECK(count_command(2u,DR_CMD_SET_ANGLE_FEEDFORWARD)==2u);
    CHECK(count_command(3u,DR_CMD_SET_ANGLE_FEEDFORWARD)==2u);
}

static void check_both_stopped(uint32_t next)
{
    tick(next);tick(next+2u);tick(next+4u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_ABORT);
    CHECK(snapshot.stop_axis_mask==0x06u && snapshot.stop_can_ok_mask==0x06u);
    CHECK(snapshot.stop_state==DR_STANDBY_STOP_TRANSMITTED);
    CHECK(count_command(2u,DR_CMD_SYSTEM)==1u && count_command(3u,DR_CMD_SYSTEM)==1u);
}
static void test_pair_failures_stop_both(void)
{
    reset(20.0f);fail_position_id=3u;tick(3000u);
    CHECK(count_command(2u,DR_CMD_SET_ANGLE_FEEDFORWARD)==0u);
    CHECK(count_command(3u,DR_CMD_SET_ANGLE_FEEDFORWARD)==0u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND && snapshot.standby_abort.can_id==0u);
    check_both_stopped(3002u);
    tick(4000u);CHECK(snapshot.standby_abort.timestamp_ms==3000u);
    CHECK(count_command(2u,DR_CMD_SYSTEM)==1u && count_command(3u,DR_CMD_SYSTEM)==1u);
    start_pair();tick(3010u);fail_wire=1u;send_result=BSP_CAN_BUSY;tick(3012u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND && snapshot.standby_abort.can_id==0u);
    CHECK(snapshot.stop_state==DR_STANDBY_STOP_BUSY && snapshot.stop_axis_mask==0x06u);
    tick(3014u);send_result=BSP_CAN_OK;tick(3062u);tick(3064u);tick(3066u);
    CHECK(snapshot.stop_can_ok_mask==0x06u && snapshot.stop_state==DR_STANDBY_STOP_TRANSMITTED);
    CHECK(snapshot.standby_abort.timestamp_ms==3012u);
    /* Busyness never consumes the three actual stop submission attempts. */
    reset(20.0f);fail_position_id=3u;send_result=BSP_CAN_BUSY;
    tick(3000u); /* Wait for a point mailbox first. */
    send_result=BSP_CAN_OK;tick(3002u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND);
    send_result=BSP_CAN_BUSY;
    for(uint32_t now=3004u;now<3300u;now+=2u)tick(now);
    CHECK(snapshot.stop_attempts<=1u);
    send_result=BSP_CAN_OK;check_both_stopped(3300u);
    /* One failed member is sufficient; do not wait for the other member. */
    start_pair();tick(3010u);complete_one=1u;fail_wire=1u;tick(3012u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND && cancelled==1u);
    complete_one=0u;check_both_stopped(3014u);
}

static void test_faults_and_latching(void)
{
    uint32_t now;
    start_pair();rx_ready=0u;tick(3062u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR);
    tick(3063u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_FEEDBACK && snapshot.standby_abort.can_id==1u);
    CHECK(snapshot.standby_abort.feedback_age_ms==61u && snapshot.standby_abort.active_can_id==2u);
    rx_ready=1u;check_both_stopped(3065u);
    CHECK(snapshot.standby_abort.timestamp_ms==3063u && snapshot.standby_abort.online_mask==0u);
    start_pair();speed_raw[1]=520;tick(3100u); /* Reproduce the user's logged spike. */
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR);
    speed_raw[1]=-541;tick(3101u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR);
    speed_raw[1]=-542;tick(3102u);
#if DR_STANDBY_SPEED_ABORT_ENABLED != 0
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SPEED && snapshot.standby_abort.can_id==2u);
    CHECK(fabsf(snapshot.standby_abort.speed_rpm+5.42f)<0.001f);
    speed_raw[1]=0;check_both_stopped(3104u);
    CHECK(fabsf(snapshot.standby_abort.speed_rpm+5.42f)<0.001f);
#else
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR && snapshot.standby_abort.reason==DR_STANDBY_REASON_NONE);
    speed_raw[2]=-546;tick(3104u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR && snapshot.standby_abort.reason==DR_STANDBY_REASON_NONE);
    speed_raw[1]=1000;tick(3106u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR && snapshot.standby_abort.reason==DR_STANDBY_REASON_NONE);
#endif
    start_pair();defer_tx=1u;tick(3010u);tick(9010u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEGMENT_TIMEOUT);
    CHECK(cancelled==1u && pending_count==0u);
    start_pair();
    for(now=3004u;now<20000u;now+=2u)
    {
        tick(now);
        if(snapshot.control_mode==DR_ARM_CTRL_STANDBY_ABORT)break;
    }
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEGMENT_TIMEOUT);
    start_pair();can.bus_off=1u;tick(3100u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_BUS_OFF);
    start_pair();snapshot.joint[3].angle_deg=NAN;snapshot.timestamp_ms=3100u;
    DrStandbyExecutor_Update(&snapshot);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_NONFINITE && snapshot.standby_abort.can_id==4u);
}

static void test_hold_and_feedback_recovery(void)
{
    const uint8_t order[]={2,3,1,4,5,6};
    unsigned i;
    uint32_t now=3400u;
    reset(2.0f);angle[5]+=720.0f;
    speed_raw[1]=-111; /* Logged startup feedback must not gate start or hold. */
    tick(3000u);tick(3399u);CHECK(tx_count==0u);
    tick(now);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD_WAIT && tx_count==1u);
    for(i=0u;i<6u;++i)
    {
        CHECK(tx[i].id==(((uint32_t)order[i]<<5)|DR_CMD_SET_ANGLE_FEEDFORWARD));
        CHECK(frame_angle(&tx[i])==angle[order[i]-1u] && raw16(&tx[i].data[4])==0u);
        defer_tx=1u;tick(now+2u);CHECK(tx_count==i+1u);
        defer_tx=0u;tick(now+4u);now+=4u;
    }
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && snapshot.position_hold_mask==0x3fu);
    CHECK(tx_count==6u);
    speed_raw[1]=66;tick(now+20u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && tx_count==6u);
    speed_raw[1]=65;tick(now+22u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && tx_count==6u);
    rx_ready=0u;tick(now+100u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD_WAIT && tx_count==6u);
    rx_ready=1u;tick(now+102u);
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && tx_count==6u);
}

static void test_reference_to_standby_and_pair_pause(float reference_offset, float j6_equivalent_offset)
{
    const float reference[]={REFERENCE_ANGLES};
    uint32_t now,pause_ms=0u,first_later_ms=0u,last_pair_ms=0u;
    uint8_t i;
    unsigned j,rest_samples=0u;
    reset(0.0f);
    for(i=0u;i<6u;++i)angle[i]=reference[i]+reference_offset;
    angle[5]+=720.0f;
    tick(2999u);tick(3000u);tick(3002u);
    CHECK(tx_count==2u && tx[0].id==0x5bu && tx[1].id==0x7bu);
    for(now=3004u;now<90000u;now+=2u)
    {
        /* Feed finite speed noise even at arrival; position alone confirms. */
        for(i=0u;i<6u;++i)
            if(driver_active[i]!=0u)angle[i]=driver_target[i];
        speed_raw[1]=-111;speed_raw[0]=80;speed_raw[3]=-94;speed_raw[4]=100;speed_raw[5]=-82;
        tick(now);
        if(snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR_WAIT && pause_ms==0u)pause_ms=now;
        CHECK(snapshot.control_mode!=DR_ARM_CTRL_STANDBY_ABORT);
        if(snapshot.control_mode==DR_ARM_CTRL_STANDBY_ABORT || snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD)break;
    }
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && snapshot.position_hold_mask==0x3fu);
    for(i=0u;i<5u;++i)CHECK(fabsf(angle[i]-goal[i])<=3.0f);
    CHECK(fabsf(angle[5]-(goal[5]+j6_equivalent_offset))<=3.0f);
    for(j=0u;j<tx_count;++j)
    {
        const uint8_t id=(uint8_t)(tx[j].id>>5);
        CHECK((tx[j].id&DR_CAN_CMD_MASK)==DR_CMD_SET_ANGLE_FEEDFORWARD);
        CHECK(abs((int16_t)(uint16_t)raw16(&tx[j].data[4]))<=416);
        CHECK(raw16(&tx[j].data[6])==0u);
        if(id==2u || id==3u)
        {
            if(id==2u && tx_ms[j]<pause_ms)
            {
                float progress2=(frame_angle(&tx[j])-reference[1]-reference_offset)/(goal[1]-reference[1]-reference_offset);
                float progress3=(frame_angle(&tx[j+1u])-reference[2]-reference_offset)/(goal[2]-reference[2]-reference_offset);
                CHECK(j+1u<tx_count && tx[j+1u].id==0x7bu && tx_ms[j]==tx_ms[j+1u]);
                CHECK(fabsf(progress2-progress3)<0.00001f);
                if(last_pair_ms!=0u)CHECK(tx_ms[j]-last_pair_ms==10u);
                last_pair_ms=tx_ms[j];
            }
        }
        else
        {
            if(first_later_ms==0u)first_later_ms=tx_ms[j];
            if(id==1u && j+3u<tx_count && (tx[j+1u].id>>5)==4u &&
               (tx[j+2u].id>>5)==5u && (tx[j+3u].id>>5)==6u)
            {
                const uint8_t slots[]={0u,3u,4u,5u};
                float progress[4];
                for(i=0u;i<4u;++i)
                {
                    const uint8_t slot=slots[i];
                    const float start=reference[slot]+reference_offset+(slot==5u?720.0f:0.0f);
                    const float end=goal[slot]+(slot==5u?j6_equivalent_offset:0.0f);
                    if (fabsf(end-start)<0.000001f)
                    {
                        /* A recorded reference may already equal the new
                         * target (e.g. horizontal J4/J5). It must stay fixed;
                         * normalized progress would divide by zero. */
                        CHECK(fabsf(frame_angle(&tx[j+i])-start)<0.0001f);
                        progress[i]=progress[0];
                    }
                    else
                    {
                        progress[i]=(frame_angle(&tx[j+i])-start)/(end-start);
                        CHECK(fabsf(progress[i]-progress[0])<0.0001f);
                    }
                }
                CHECK(tx_ms[j]==tx_ms[j+1u] && tx_ms[j+2u]==tx_ms[j+3u]);
                CHECK(tx_ms[j+2u]-tx_ms[j]==2u);
                ++rest_samples;
            }
        }
    }
    CHECK(pause_ms!=0u && first_later_ms-pause_ms>=400u);
    CHECK(rest_samples>10u);
}

static void test_start_without_speed_settle(void)
{
    reset(20.0f);
    speed_raw[1]=-111;tick(2999u);
    CHECK(tx_count==0u);
    speed_raw[1]=100;tick(3000u);
    CHECK(tx_count==2u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR);
    reset(20.0f);rx_ready=0u;tick(3000u);
    CHECK(tx_count==0u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_WAIT);
    rx_ready=1u;tick(3002u);
    CHECK(tx_count==2u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR);
}

static void start_rest(void)
{
    reset(20.0f);angle[1]=goal[1];angle[2]=goal[2];
    tick(3000u);tick(3399u);
    CHECK(tx_count==0u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR_WAIT);
    tick(3400u);
    CHECK(snapshot.active_axis_mask==0x39u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_RETURN);
    CHECK(tx_count==2u && (tx[0].id>>5)==1u && (tx[1].id>>5)==4u);
}

static void test_rest_busy_and_partial_failure(void)
{
    unsigned i;
    start_rest();send_result=BSP_CAN_BUSY;tick(3402u);tick(3410u);
    CHECK(tx_count==2u && snapshot.standby_abort.reason==DR_STANDBY_REASON_NONE);
    send_result=BSP_CAN_OK;tick(3500u);
    CHECK(tx_count==4u && (tx[2].id>>5)==5u && (tx[3].id>>5)==6u);
    CHECK(frame_angle(&tx[2])==angle[4] && frame_angle(&tx[3])==angle[5]);
    tick(3502u);CHECK(tx_count==6u && (tx[4].id>>5)==1u);
    tick(3504u);CHECK(tx_count==8u && (tx[6].id>>5)==5u);
    CHECK(fabsf(frame_angle(&tx[4])-angle[0])<0.001f);
    CHECK(fabsf(frame_angle(&tx[6])-angle[4])<0.001f);
    start_rest();fail_position_id=6u;tick(3402u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND && snapshot.stop_axis_mask==0x39u);
    for(i=0u;i<8u;++i)tick(3404u+i*2u);
    CHECK(snapshot.stop_can_ok_mask==0x39u && snapshot.stop_state==DR_STANDBY_STOP_TRANSMITTED);
    for(i=0u;i<6u;++i)
        CHECK(count_command((uint8_t)(i+1u),DR_CMD_SYSTEM)==((0x39u & (1u<<i))!=0u?1u:0u));
    CHECK(snapshot.standby_abort.timestamp_ms==3402u);
    /* A completed first batch is never replayed if the second is delayed. */
    start_rest();complete_one=1u;tick(3402u);defer_tx=1u;tick(3420u);
    CHECK(tx_count==2u);
    defer_tx=0u;complete_one=0u;tick(3422u);
    CHECK(tx_count==4u && (tx[2].id>>5)==5u);
    fail_wire=1u;tick(3424u);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND && snapshot.stop_axis_mask==0x39u);
    for(i=0u;i<8u;++i)tick(3426u+i*2u);
    CHECK(snapshot.stop_can_ok_mask==0x39u && snapshot.standby_abort.timestamp_ms==3424u);
}

#if SELF_CTRL_DIRECTION_PROBE != 0
static void probe_follow(uint32_t now)
{
    uint8_t i;
    for(i=0u;i<6u;++i)if(driver_active[i]!=0u)
    {angle[i]=driver_target[i];speed_raw[i]=driver_speed_raw[i];}
    tick(now);
}

static void test_direction_round_and_one_shot(float initial_offset)
{
    const uint8_t slots[]={0u,3u,4u,5u};
    uint16_t stages=0u,confirmed=0u;
    uint8_t previous_stage=0u,previous_mode=0u,i;
    uint32_t now,initial_hold_ms=0u;
    unsigned count;
    char buffer[768];bsp_uart_stats_t uart={0};
    reset(initial_offset);angle[5]+=720.0f;
    for(now=3000u;now<90000u;now+=2u)
    {
        uint8_t stage;
        probe_follow(now);stage=snapshot.direction_probe_stage;
        CHECK(snapshot.control_mode!=DR_ARM_CTRL_STANDBY_ABORT);
        CHECK(stage<=9u && stage>=previous_stage && stage<=previous_stage+1u);
        if(stage==0u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && initial_hold_ms==0u)
            initial_hold_ms=now;
        if(stage==1u && previous_stage==0u)
            CHECK(initial_hold_ms!=0u && now-initial_hold_ms==DR_DIRECTION_HOLD_MS);
        stages|=(uint16_t)(1u<<stage);
        if(stage>=1u && stage<=8u && stage==previous_stage &&
           snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && previous_mode==DR_ARM_CTRL_STANDBY_HOLD)
        {
            const uint8_t slot=slots[(stage-1u)/2u];
            for(i=0u;i<6u;++i)
            {
                float expected=goal[i]+initial_offset+(i==5u?720.0f:0.0f);
                if((stage&1u)!=0u && i==slot)expected+=DR_DIRECTION_STEP_DEG;
                CHECK(fabsf(angle[i]-expected)<0.003f);
            }
            confirmed|=(uint16_t)(1u<<stage);
        }
        previous_stage=stage;previous_mode=snapshot.control_mode;
        if(stage==9u)break;
    }
    CHECK(stages==0x03ffu && confirmed==0x01feu);
    CHECK(snapshot.direction_probe_stage==9u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD);
    CHECK(count_command(2u,DR_CMD_SET_ANGLE_FEEDFORWARD)==1u && count_command(3u,DR_CMD_SET_ANGLE_FEEDFORWARD)==1u);
    for(i=0u;i<6u;++i)CHECK(fabsf(angle[i]-goal[i]-initial_offset-(i==5u?720.0f:0.0f))<0.003f);
    count=tx_count;
    for(i=0u;i<50u;++i)probe_follow(now+2u+(uint32_t)i*100u);
    CHECK(tx_count==count && snapshot.direction_probe_stage==9u);
    CHECK(DrTelemetry_Format(&snapshot,&uart,buffer,sizeof(buffer))>0u);
    CHECK(strstr(buffer,"SC2 directionQ")!=NULL && strstr(buffer,"dir=DONE")!=NULL);
    snapshot.seq=snapshot.timestamp_ms=snapshot.missed_deadlines=UINT32_MAX;
    snapshot.can.tx_requests=snapshot.can.tx_enqueued=snapshot.can.tx_completed=UINT32_MAX;
    snapshot.can.tx_failed=snapshot.can.tx_busy=snapshot.can.tx_error=snapshot.can.rx_overflow=UINT32_MAX;
    uart.errors=UINT32_MAX;
    for(i=0u;i<6u;++i)
    {snapshot.joint[i].angle_deg=-7999; snapshot.joint[i].speed_rpm=-327.68f;
     snapshot.joint[i].torque_nm=-327.68f; snapshot.joint[i].feedback_age_ms=UINT32_MAX-3u;}
    CHECK(DrTelemetry_Format(&snapshot,&uart,buffer,sizeof(buffer))>0u && strstr(buffer,"J6 id=6")!=NULL);
}

static void test_direction_failure_never_advances(void)
{
    uint32_t now,failed_at;
    uint8_t stage;
    reset(0.0f);
    for(now=3000u;now<15000u;now+=2u)
    {
        probe_follow(now);
        if(snapshot.direction_probe_stage==1u && can.tx_in_flight!=0u)break;
    }
    CHECK(now<15000u);
    fail_wire=1u;failed_at=now+2u;probe_follow(failed_at);
    CHECK(snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND && snapshot.stop_axis_mask==0x39u);
    stage=snapshot.direction_probe_stage;
    for(now=failed_at+2u;now<failed_at+10000u;now+=2u)probe_follow(now);
    CHECK(snapshot.direction_probe_stage==stage && snapshot.control_mode==DR_ARM_CTRL_STANDBY_ABORT);
    CHECK(snapshot.stop_can_ok_mask==0x39u && snapshot.standby_abort.timestamp_ms==failed_at);
}
#endif

static void test_range_scenario(int scenario)
{
    uint32_t now;
    uint8_t i;
    unsigned j;
    dr_motor_angle_range_t range;
    range_scenario=scenario;
    rx_ready=1u;send_result=BSP_CAN_OK;
    for(i=0u;i<6u;++i)angle[i]=goal[i];
    angle[5]=72.001f; /* Reproduces the half-turn flip to 252 degrees. */
    DrStandbyExecutor_Init(0u);
    for(now=0u;now<=6000u;now+=2u)
    {
        tick(now);
        if(snapshot.j6_range.state==1u)break;
    }
    DrMotorService_GetJ6Range(&range);
    if(scenario==3 || scenario==8 || scenario==12)
    {
        CHECK(range.state==2u && range.error==1u && range.attempts==1u);
        CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_WAIT);
        CHECK(j6_stream==1u && range.phase==6u);
        CHECK(count_command(6u,DR_CMD_SET_ANGLE_FEEDFORWARD)==0u);
        CHECK(count_command(6u,DR_CMD_READ_PROPERTY)==(scenario==12?6u:1u));
        CHECK(snapshot.joint[5].feedback_count>100u); /* Periodic traffic still consumed during reads. */
        CHECK(snapshot.joint[5].angle_deg==72.001f);
        return;
    }
    if(scenario==10 || scenario==11)
    {
        CHECK(range.state==2u && range.error==(scenario==10?4u:5u));
        CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_WAIT);
        CHECK(count_command(6u,DR_CMD_SET_ANGLE_FEEDFORWARD)==0u);
        return;
    }
    if(scenario==4 || scenario==5 || scenario==7)
    {
        CHECK(range.state==2u && range.error==2u);
        CHECK(j6_stream==1u && range.phase==6u);
        CHECK(count_command(6u,DR_CMD_SET_ANGLE_FEEDFORWARD)==0u);
        return;
    }
    CHECK(range.state==1u);
    CHECK(range.limited==(scenario==0 || scenario==14?0u:1u));
    if(scenario==2)CHECK(range.min_deg==-120.0f && range.max_deg==120.0f);
    else if(scenario==13)CHECK(range.min_deg==-179.0f && range.max_deg==179.0f && range.runtime_enabled==0u);
    else if(scenario!=0 && scenario!=14)CHECK(range.min_deg==-180.0f && range.max_deg==180.0f);
    CHECK(j6_stream==1u && range.phase==6u);
    if(scenario==9 || scenario==12 || scenario==13 || scenario==14)CHECK(range.no_echo_replies==6u);
    CHECK(snapshot.joint[5].angle_deg==72.001f);
    if(scenario!=6 && scenario!=13)return;
    for(now+=2u;now<60000u;now+=2u)
    {
        for(i=0u;i<6u;++i)if(driver_active[i]!=0u)angle[i]=driver_target[i];
        tick(now);
        CHECK(snapshot.control_mode!=DR_ARM_CTRL_STANDBY_ABORT);
        if(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD)break;
    }
    CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD);
    CHECK(fabsf(angle[5]+108.0f)<0.001f && snapshot.j6_target_deg==-108.0f);
#if SELF_CTRL_DIRECTION_PROBE != 0
    {
        const uint8_t slots[]={0u,3u,4u,5u};
        const unsigned j2_count=count_command(2u,DR_CMD_SET_ANGLE_FEEDFORWARD);
        const unsigned j3_count=count_command(3u,DR_CMD_SET_ANGLE_FEEDFORWARD);
        uint16_t seen=1u,confirmed=0u;
        unsigned stopped_count;
        for(now+=2u;now<90000u;now+=2u)
        {
            uint8_t stage;
            probe_follow(now);stage=snapshot.direction_probe_stage;
            CHECK(snapshot.control_mode!=DR_ARM_CTRL_STANDBY_ABORT);
            if(snapshot.control_mode==DR_ARM_CTRL_STANDBY_ABORT)break;
            seen|=(uint16_t)(1u<<stage);
            if(stage>=1u && stage<=8u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD)
            {
                /* Entry into a new stage retains the previous HOLD for one
                 * task cycle. Check the endpoint only after its motion began. */
                const uint8_t slot=slots[(stage-1u)/2u];
                const float expected=goal[slot]+((stage&1u)!=0u?DR_DIRECTION_STEP_DEG:0.0f);
                if(fabsf(angle[slot]-expected)<0.003f)confirmed|=(uint16_t)(1u<<stage);
            }
            if(stage==9u)break;
        }
        CHECK(seen==0x03ffu && confirmed==0x01feu);
        CHECK(snapshot.direction_probe_stage==9u && snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD);
        CHECK(snapshot.j6_range.no_echo_replies==6u && j6_stream==1u);
        CHECK(count_command(2u,DR_CMD_SET_ANGLE_FEEDFORWARD)==j2_count);
        CHECK(count_command(3u,DR_CMD_SET_ANGLE_FEEDFORWARD)==j3_count);
        for(i=0u;i<6u;++i)CHECK(fabsf(angle[i]-goal[i])<0.003f);
        stopped_count=tx_count;
        for(i=0u;i<50u;++i)probe_follow(now+2u+(uint32_t)i*100u);
        CHECK(tx_count==stopped_count && snapshot.direction_probe_stage==9u);
    }
#endif
    for(j=0u;j<tx_count;++j)
        if(tx[j].id==0xdbu)CHECK(frame_angle(&tx[j])>=range.min_deg && frame_angle(&tx[j])<=range.max_deg);
}

static void test_telemetry_real_sampling_phase(void)
{
    dr_arm_diagnostics_snapshot_t state={0};
    bsp_uart_stats_t uart={0};
    char buffer[768];
    unsigned diag=0u,j;
    for(j=0u;j<30u;++j)
    {
        state.seq=1u+j*50u;
        state.timestamp_ms=4u+j*100u;
        CHECK(DrTelemetry_Format(&state,&uart,buffer,sizeof(buffer))>0u);
        if(strstr(buffer,"J6_RANGE")!=NULL)++diag;
    }
    CHECK(diag==3u); /* Actual 2-ms snapshots, sampled every 100 ms. */
}

static void test_j12_range(int scenario)
{
    uint32_t now, busy_until=0u;
    uint8_t i, done=0u, busy_used=0u;
    unsigned n;
    dr_motor_angle_range_t invalid;
    dr_can_frame_t encoded;
    const uint8_t float_bytes[]={0xE9u,0x79u,0u,0u,0u,0u,0x40u,0x43u}; /* key 31209, float 192 */
    CHECK(DrProtocol_EncodeWritePropertyF32(2u,31209u,192.0f,&encoded)==DR_PROTO_OK);
    CHECK(encoded.standard_id==0x5fu && memcmp(encoded.data,float_bytes,8u)==0);
    CHECK(DrProtocol_EncodeWritePropertyF32(0u,31202u,1.0f,&encoded)==DR_PROTO_ERR_NODE_ID);
    CHECK(DrProtocol_EncodeWritePropertyF32(1u,31202u,NAN,&encoded)==DR_PROTO_ERR_NOT_FINITE);
    DrMotorService_GetJ12Range(2u,&invalid);
    CHECK(invalid.state==2u && invalid.error==2u);
    j12_scenario=scenario;rx_ready=1u;send_result=BSP_CAN_OK;
    for(i=0u;i<6u;++i)angle[i]=goal[i];
    for(i=0u;i<2u;++i)
    {
        if(scenario==13)j12_properties[i][0]=0.0f;
        if(scenario==1)j12_properties[i][3]=1.0f;
        if(scenario==2)
        {
            j12_properties[i][1]=j12_properties[i][4]=goal[i]-DR_STANDBY_J12_HALF_RANGE_DEG;
            j12_properties[i][2]=j12_properties[i][5]=goal[i]+DR_STANDBY_J12_HALF_RANGE_DEG;
        }
    }
    if(scenario==8)angle[0]=goal[0]+DR_STANDBY_J12_HALF_RANGE_DEG+1.0f;
    DrStandbyExecutor_Init(0u);
    for(now=0u;now<9000u;now+=2u)
    {
        if(busy_until!=0u && now>=busy_until)send_result=BSP_CAN_OK;
        tick(now);
        if(scenario==11 && busy_used==0u && snapshot.j12_range[0].phase==7u)
        {send_result=BSP_CAN_BUSY;busy_until=now+20u;busy_used=1u;}
        if(snapshot.j12_range[0].state!=0u && snapshot.j12_range[1].state!=0u){done=1u;break;}
        for(n=0u;n<tx_count;++n)
            CHECK((tx[n].id&31u)!=DR_CMD_SET_ANGLE_FEEDFORWARD);
    }
    CHECK(done!=0u);
    if(scenario==3 || scenario==4 || scenario==5 || scenario==6 || scenario==7 || scenario==8 || scenario==9 || scenario==12 || scenario==14)
    {
        const uint8_t slot=scenario==14?1u:0u;
        const uint8_t error=(scenario==3 || scenario==14)?7u:(scenario==4 || scenario==5)?3u:
            (scenario==6 || scenario==12)?1u:scenario==7?2u:scenario==8?6u:5u;
        CHECK(snapshot.j12_range[slot].state==2u && snapshot.j12_range[slot].error==error);
        if(scenario==14)CHECK(snapshot.j12_range[0].state==1u);
        CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_WAIT);
        for(n=0u;n<tx_count;++n)CHECK((tx[n].id&31u)!=DR_CMD_SET_ANGLE_FEEDFORWARD);
        if(scenario!=9)CHECK(j12_stream[0]==1u);
        if(scenario==6 || scenario==7 || scenario==8)CHECK(snapshot.j12_range[0].write_mask==0u);
    }
    else
    {
        for(i=0u;i<2u;++i)
        {
            const dr_motor_angle_range_t *r=&snapshot.j12_range[i];
            CHECK(r->state==1u && r->phase==6u && r->error==0u && r->config_enabled==1u);
            CHECK(r->runtime_enabled==(scenario==1?1u:0u));
            CHECK(fabsf(r->min_deg-(goal[i]-180.0f))<0.001f && fabsf(r->max_deg-(goal[i]+180.0f))<0.001f);
            CHECK(r->write_mask==(scenario==2?0u:scenario==13?0x37u:0x36u));
            CHECK(j12_stream[i]==1u && j12_reads[i]==(scenario==2?6u:12u));
            if(scenario==10)CHECK(r->no_echo_replies==12u);
        }
        if(scenario==11)CHECK(busy_used==1u && can.tx_busy>0u);
    }
    for(n=0u;n<tx_count;++n)
    {
        const bsp_can_frame_t *frame=&tx[n];
        const unsigned command=frame->id&31u,node=frame->id>>5;
        CHECK(command!=DR_CMD_SYSTEM); /* No save, reset or motor-zero command. */
        if(command==DR_CMD_WRITE_PROPERTY && raw16(frame->data)!=DR_PARAM_KEY_STATE_FEEDBACK_ENABLE &&
           raw16(frame->data)!=DR_PARAM_KEY_STATE_FEEDBACK_INTERVAL_MS)
            CHECK((node==1u || node==2u) && range_key(raw16(frame->data))>=0);
    }
}

#if SELF_CTRL_STATIC_CALIBRATION != 0
static void test_static_collection(int scenario)
{
    uint32_t now,done_at=0u,loss_until=0u;
    uint8_t i,seen[7][2]={{0}},injected=0u;
    unsigned n;
    static_scenario=scenario;rx_ready=1u;send_result=BSP_CAN_OK;
    for(i=0u;i<6u;++i)angle[i]=goal[i];
    DrStandbyExecutor_Init(0u);
    for(now=0u;now<240000u;now+=2u)
    {
        if(loss_until!=0u && now>=loss_until)rx_ready=1u;
        for(i=0u;i<6u;++i)if(driver_active[i])angle[i]=driver_target[i];
        tick(now);
        if(scenario==3 && injected==0u && snapshot.static_cal.phase==DR_SC_APPROACH &&
           snapshot.control_mode==DR_ARM_CTRL_STANDBY_PAIR && can.tx_in_flight!=0u)
        {fail_wire=1u;injected=1u;}
        if(scenario==3 && snapshot.static_cal.phase==DR_SC_ABORT)
        {
            const uint8_t completed=snapshot.static_cal.completed;
            CHECK(injected && snapshot.standby_abort.reason==DR_STANDBY_REASON_SEND);
            for(now+=2u;now<240000u;now+=100u)tick(now);
            CHECK(snapshot.static_cal.phase==DR_SC_ABORT && snapshot.static_cal.completed==completed);
            return;
        }
        if(scenario==4 && injected==0u && snapshot.static_cal.phase==DR_SC_SAMPLE)
        {rx_ready=0u;loss_until=now+200u;injected=1u;}
        CHECK(snapshot.control_mode!=DR_ARM_CTRL_STANDBY_ABORT);
        if(snapshot.control_mode==DR_ARM_CTRL_STANDBY_ABORT)break;
        if(snapshot.static_cal.phase==DR_SC_SAMPLE)
        {
            const uint8_t pose=snapshot.static_cal.pose,pass=snapshot.static_cal.direction==1?0u:1u;
            CHECK(snapshot.control_mode==DR_ARM_CTRL_STANDBY_HOLD && pose<7u);
            seen[pose][pass]=1u;
        }
        if(snapshot.static_cal.phase==DR_SC_DONE){done_at=now;break;}
    }
    CHECK(done_at!=0u && snapshot.static_cal.completed==14u && snapshot.static_cal.done_window==(scenario==4?15u:14u));
    for(i=0u;i<7u;++i)CHECK(seen[i][0] && seen[i][1]);
    for(i=0u;i<6u;++i)CHECK(fabsf(angle[i]-goal[i])<0.004f);
    for(i=0u;i<3u;++i)
    {
        const dr_motor_info_t *info=&snapshot.motor_info[i];
        if(i==0u && (scenario==1 || scenario==2))CHECK(info->state==2u && info->error==(scenario==1?1u:2u));
        else CHECK(info->state==1u && info->valid_mask==15u && isinf(info->values[3]));
    }
    n=tx_count;
    for(now=done_at+2u;now<done_at+10000u;now+=2u)tick(now);
    CHECK(tx_count==n && snapshot.static_cal.phase==DR_SC_DONE);
    for(n=0u;n<tx_count;++n)
    {
        const uint8_t command=(uint8_t)(tx[n].id&31u);
        CHECK(command!=DR_CMD_SET_TORQUE && command!=DR_CMD_SET_SPEED && command!=DR_CMD_SET_ANGLE_TRAPEZOID && command!=DR_CMD_SYSTEM);
        if(command==DR_CMD_SET_ANGLE_FEEDFORWARD)CHECK(tx[n].data[6]==0u && tx[n].data[7]==0u);
    }
    printf("STATIC_SIM completed_ms=%lu frames=%u windows=%lu\n",(unsigned long)done_at,tx_count,(unsigned long)snapshot.static_cal.window);
}
#endif

int main(int argc,char **argv)
{
    CHECK(DrMotorService_Init()==DR_MOTOR_SERVICE_OK);
#if SELF_CTRL_STATIC_CALIBRATION != 0
    if(argc==3 && strcmp(argv[1],"static")==0){test_static_collection(atoi(argv[2]));return failures==0?0:1;}
#endif
    if(argc==3 && strcmp(argv[1],"j12")==0){test_j12_range(atoi(argv[2]));return failures==0?0:1;}
    if(argc==2){test_range_scenario(atoi(argv[1]));return failures==0?0:1;}
    test_telemetry_real_sampling_phase();
    test_encoding_and_guards();
    test_position_point_encoding();
    test_pair_stream_and_no_intermediate_settle();
    test_busy_prevalidation_and_shared_cursor();
    test_pair_failures_stop_both();
    test_faults_and_latching();
    test_start_without_speed_settle();
    test_rest_busy_and_partial_failure();
    test_hold_and_feedback_recovery();
    test_reference_to_standby_and_pair_pause(0.0f,720.0f);
    /* J6 +5 deg crosses the nearest-equivalent half-turn boundary at -108. */
    test_reference_to_standby_and_pair_pause(5.0f,1080.0f);
    test_reference_to_standby_and_pair_pause(-5.0f,720.0f);
#if SELF_CTRL_DIRECTION_PROBE != 0
    test_direction_round_and_one_shot(0.0f);
    test_direction_round_and_one_shot(2.0f);
    test_direction_failure_never_advances();
#endif
    return failures==0?0:1;
}
