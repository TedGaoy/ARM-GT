#include "dr_teach_stream.h"
#include <string.h>
static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1]<<8)); }
static uint32_t u32(const uint8_t *p) { return (uint32_t)u16(p) | ((uint32_t)u16(p+2)<<16); }
static uint16_t crc(const uint8_t *p)
{
    uint16_t c=0xffffu; uint8_t i,j;
    for(i=0;i<36u;++i) { c^=(uint16_t)p[i]<<8; for(j=0;j<8u;++j)c=(uint16_t)((c&0x8000u)?((uint32_t)c<<1)^0x1021u:(uint32_t)c<<1); }
    return c;
}
void DrTeach_Init(dr_teach_stream_t *s)
{ memset(s,0,sizeof(*s)); s->status.free=DR_TEACH_QUEUE; s->status.accepted=0xffffu; }
void DrTeach_Abort(dr_teach_stream_t *s,uint8_t e)
{ s->status.state=DR_TEACH_ERROR;s->status.error=e;s->count=0;s->stop=1u;s->status.free=DR_TEACH_QUEUE; }
uint8_t DrTeach_Byte(dr_teach_stream_t *s,uint8_t b)
{
    uint8_t op,i; uint16_t session,index; uint32_t t; dr_teach_point_t *point;
    if(s->used==0u && b!=0x54u)return 0;
    if(s->used==1u && b!=0x52u) {s->used=b==0x54u?1u:0u;return 0;}
    s->bytes[s->used++]=b;
    if(s->used<DR_TEACH_FRAME_SIZE)return 0;
    s->used=0;
    if(crc(s->bytes)!=u16(s->bytes+36)) {++s->status.crc_errors;return 0;}
    op=s->bytes[2];session=u16(s->bytes+4);index=u16(s->bytes+6);t=u32(s->bytes+8);
    if(op==1u) {
        if(session==s->status.session && (s->status.state==DR_TEACH_ARMING || s->status.state==DR_TEACH_READY))return 6u;
        if(s->status.state==DR_TEACH_RUN || s->status.state==DR_TEACH_ARMING)return 0;
        DrTeach_Init(s);s->status.session=session;s->status.state=DR_TEACH_ARMING;return op;
    }
    if(op==6u)return op; /* Query: also discovers firmware capability. */
    if(session!=s->status.session)return 0;
    if(op==4u) {s->stop=1;s->count=0;s->status.free=DR_TEACH_QUEUE;s->status.state=DR_TEACH_HOLD;return op;}
    if(op==5u) {s->stop=1;s->resume=1;s->count=0;s->status.free=DR_TEACH_QUEUE;s->status.state=DR_TEACH_IDLE;return op;}
    if(op==3u && s->status.state==DR_TEACH_READY && s->count>=2u) {
        s->current=s->queue[s->head];s->head=(uint8_t)((s->head+1u)%DR_TEACH_QUEUE);--s->count;
        s->status.free=(uint8_t)(DR_TEACH_QUEUE-s->count);s->status.state=DR_TEACH_RUN;
        s->tick=0;s->status.ms=0;return op;
    }
    if(op!=2u || (s->status.state!=DR_TEACH_READY && s->status.state!=DR_TEACH_RUN && s->status.state!=DR_TEACH_AT_START))return 0;
    if(index!=s->next) { /* One outstanding transport batch, duplicate retransmit is harmless. */
        if(index<s->next)return op;
        ++s->status.sequence_gaps;return 0;
    }
    if(s->count==DR_TEACH_QUEUE)return 0;
    if((s->next==0u && s->last_time==0u && s->status.accepted==0xffffu && t!=0u) ||
       (s->status.accepted!=0xffffu && (t<=s->last_time || t-s->last_time>1000u)) || t>86400000u) {
        DrTeach_Abort(s,2u);return 0;
    }
    point=&s->queue[(s->head+s->count)%DR_TEACH_QUEUE];
    for(i=0;i<6u;++i) {
        const int32_t v=(int32_t)u32(s->bytes+12u+4u*i);
        if(v<=-8000000 || v>=8000000) {DrTeach_Abort(s,3u);return 0;}
        point->mdeg[i]=v;
    }
    point->ms=t;point->last=s->bytes[3]&3u;
    ++s->count;s->last_time=t;s->status.accepted=index;++s->next;
    s->status.free=(uint8_t)(DR_TEACH_QUEUE-s->count);return op;
}
uint8_t DrTeach_Step(dr_teach_stream_t *s,uint32_t now,uint8_t ready,float q[6])
{
    uint8_t i; dr_teach_point_t *next; float f;
    if(s->status.state==DR_TEACH_ARMING && ready)s->status.state=DR_TEACH_READY;
    if(s->status.state!=DR_TEACH_RUN || !ready)return 0;
    if(s->tick==0u)s->tick=now;
    if((uint32_t)(now-s->tick)<20u)return 0;
    while(s->count && s->queue[s->head].ms<=s->status.ms) {
        s->current=s->queue[s->head];s->head=(uint8_t)((s->head+1u)%DR_TEACH_QUEUE);--s->count;
    }
    s->status.free=(uint8_t)(DR_TEACH_QUEUE-s->count);
    if(!s->count && !(s->current.last&3u)) {
        if(!s->empty_since)s->empty_since=now;
        if((uint32_t)(now-s->empty_since)>500u)DrTeach_Abort(s,4u);
        s->tick=now;return 0; /* Freeze path time; never catch up after a delay. */
    }
    s->empty_since=0;
    next=s->count?&s->queue[s->head]:&s->current;
    f=next->ms>s->current.ms?(float)(s->status.ms-s->current.ms)/(float)(next->ms-s->current.ms):0.0f;
    for(i=0;i<6u;++i)q[i]=((float)s->current.mdeg[i]+f*(float)(next->mdeg[i]-s->current.mdeg[i]))*0.001f;
    return 1;
}
void DrTeach_AcceptStep(dr_teach_stream_t *s,uint32_t now)
{
    s->tick=now;
    if(s->current.last&2u)s->status.state=DR_TEACH_AT_START;
    else if((s->current.last&1u) && !s->count)s->status.state=DR_TEACH_HOLD;
    else s->status.ms+=20u;
}
void DrTeach_ReleaseStart(dr_teach_stream_t *s,uint32_t now)
{
    if(s->status.state!=DR_TEACH_AT_START)return;
    s->current.last&=1u;s->status.ms+=20u;s->tick=now;s->status.state=DR_TEACH_RUN;
}
