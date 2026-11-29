#include "dr_teach_runtime.h"
#include "dr_teach_stream.h"
#include "dr_arm_diagnostics_snapshot.h"
#include "dr_gravity_runtime.h"
#include "bsp_uart.h"
#include <math.h>
static dr_teach_stream_t s;
static uint8_t initialized;
void DrTeachRuntime_Update(dr_arm_diagnostics_snapshot_t *p)
{
    uint8_t byte,op,i; uint16_t budget=128u; float q[6];
    const uint8_t fresh=(p->online_mask&p->valid_mask&p->setup_done_mask)==0x3fu;
    DrMotorService_GetJ12Range(0u,&p->j12_range[0]);
    DrMotorService_GetJ12Range(1u,&p->j12_range[1]);
    DrMotorService_GetJ6Range(&p->j6_range);
    if(!initialized) {DrTeach_Init(&s);initialized=1;}
    while(budget-- && BspUart_ReadByte(&byte)) {
        op=DrTeach_Byte(&s,byte);
        if(op==1u) {
            if(!DrGravityRuntime_Engaged() || DrGravityRuntime_State()==DR_GC_FAULT)DrTeach_Abort(&s,5u);
            else DrGravityRuntime_Request(0u);
        }
    }
    if(s.stop) {
        if(DrGravityRuntime_Engaged())DrGravityRuntime_Request(0u);
        if(fresh) {DrGravityRuntime_StopPosition(p);s.stop=0;}
    }
    if(s.resume) {DrGravityRuntime_Request(1u);s.resume=0;}
    if((s.status.state==DR_TEACH_READY || s.status.state==DR_TEACH_RUN || s.status.state==DR_TEACH_AT_START) && !fresh) {
        DrTeach_Abort(&s,6u);
    }
    if(s.status.state==DR_TEACH_AT_START && fresh && DrGravityRuntime_PositionReady()) {
        uint8_t arrived=1u;
        for(i=0;i<6u;++i)if(fabsf(p->joint[i].angle_deg-(float)s.current.mdeg[i]*0.001f)>3.0f)arrived=0u;
        if(arrived)DrTeach_ReleaseStart(&s,p->timestamp_ms);
    }
    if(DrTeach_Step(&s,p->timestamp_ms,DrGravityRuntime_PositionReady(),q)) {
        uint8_t ok=1;
        /* Validate measured startup continuity and the driver ranges already read.
         * Do not wrap native angles or apply the reduction ratio a second time. */
        for(i=0;i<6u;++i) {
            const dr_motor_angle_range_t *r=i<2u?&p->j12_range[i]:(i==5u?&p->j6_range:0);
            if((s.status.ms==0u && fabsf(q[i]-p->joint[i].angle_deg)>3.0f) ||
                (r && r->state==1u && r->limited && (q[i]<r->min_deg || q[i]>r->max_deg)))ok=0;
        }
        if(!ok)DrTeach_Abort(&s,7u);
        else if(DrGravityRuntime_Position(q))DrTeach_AcceptStep(&s,p->timestamp_ms);
    }
    p->teach=s.status;
    /* HOLD means last requested batch completed, not physical arrival. */
    if(p->teach.state==DR_TEACH_HOLD && !DrGravityRuntime_PositionReady())p->teach.state=DR_TEACH_RUN;
    if(DrGravityRuntime_State()==DR_GC_FAULT && s.status.state!=DR_TEACH_IDLE) {
        DrTeach_Abort(&s,8u);p->teach=s.status;
    }
}
