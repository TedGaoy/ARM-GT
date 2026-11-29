#include "dr_teach_stream.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static uint8_t bytes[38];
static void put(uint8_t *p,uint32_t value,unsigned n)
{ unsigned i;for(i=0;i<n;++i)p[i]=(uint8_t)(value>>(8u*i)); }
static void make(uint8_t op,uint16_t session,uint16_t index,uint32_t t,int32_t q,uint8_t last)
{
    uint16_t c=0xffffu;unsigned i,j;
    memset(bytes,0,sizeof(bytes));bytes[0]='T';bytes[1]='R';bytes[2]=op;bytes[3]=last;
    put(bytes+4,session,2);put(bytes+6,index,2);put(bytes+8,t,4);
    for(i=0;i<6;++i)put(bytes+12+4*i,(uint32_t)q,4);
    for(i=0;i<36;++i) {c^=(uint16_t)bytes[i]<<8;for(j=0;j<8;++j)c=(uint16_t)((c&0x8000u)?((uint32_t)c<<1)^0x1021u:(uint32_t)c<<1);}
    put(bytes+36,c,2);
}
static uint8_t feed(dr_teach_stream_t *s)
{unsigned i;uint8_t result=0;for(i=0;i<38;++i)result=DrTeach_Byte(s,bytes[i]);return result;}
static void ready(dr_teach_stream_t *s)
{float q[6];DrTeach_Init(s);make(1,17,0,0,0,0);assert(feed(s)==1);assert(!DrTeach_Step(s,10,0,q));assert(s->status.state==DR_TEACH_ARMING);assert(!DrTeach_Step(s,12,1,q));assert(s->status.state==DR_TEACH_READY);}
int main(void)
{
    dr_teach_stream_t s;float q[6];unsigned i;
    ready(&s);make(2,17,0,0,-1000,0);assert(feed(&s)==2);
    make(2,17,1,100,1000,1);assert(feed(&s)==2);assert(s.count==2);
    assert(feed(&s)==2 && s.count==2); /* Duplicate accepted point, no duplicate execution. */
    make(3,17,0,0,0,0);assert(feed(&s)==3);
    assert(!DrTeach_Step(&s,20,1,q));assert(DrTeach_Step(&s,40,1,q));assert(fabsf(q[0]+1)<1e-5f);
    DrTeach_AcceptStep(&s,40);assert(s.status.ms==20);
    assert(!DrTeach_Step(&s,200,0,q));assert(s.status.ms==20); /* CAN busy: freeze path clock. */
    assert(DrTeach_Step(&s,220,1,q));assert(fabsf(q[0]+.6f)<1e-5f);DrTeach_AcceptStep(&s,220);
    for(i=0;i<5;++i)if(DrTeach_Step(&s,240+i*20,1,q))DrTeach_AcceptStep(&s,240+i*20);
    assert(s.status.state==DR_TEACH_HOLD);assert(fabsf(q[0]-1)<1e-5f);
    ready(&s);make(2,99,0,0,0,0);assert(!feed(&s) && s.count==0); /* Wrong session. */
    make(2,17,0,0,0,0);bytes[25]^=1;assert(!feed(&s) && s.count==0); /* CRC. */
    make(2,17,1,20,0,0);assert(!feed(&s) && s.status.sequence_gaps==1 && s.status.state==DR_TEACH_READY);
    make(2,17,0,0,0,0);assert(feed(&s)==2 && s.status.accepted==0); /* Recover first missing frame. */
    ready(&s);make(2,17,0,20,0,0);assert(!feed(&s) && s.status.error==2);
    ready(&s);make(2,17,0,0,8000000,0);assert(!feed(&s) && s.status.error==3);
    ready(&s);
    for(i=0;i<DR_TEACH_QUEUE;++i) {make(2,17,(uint16_t)i,20*i,0,0);assert(feed(&s)==2);}
    make(2,17,12,240,0,0);assert(!feed(&s) && s.count==DR_TEACH_QUEUE);
    make(4,17,0,0,0,0);assert(feed(&s)==4 && s.stop && s.count==0);
    assert(!DrTeach_Step(&s,900,1,q));
    ready(&s);make(2,17,0,0,0,0);assert(feed(&s)==2);make(2,17,1,20,0,0);assert(feed(&s)==2);
    make(3,17,0,0,0,0);assert(feed(&s)==3);(void)DrTeach_Step(&s,20,1,q);
    assert(DrTeach_Step(&s,40,1,q));DrTeach_AcceptStep(&s,40);
    assert(!DrTeach_Step(&s,60,1,q));assert(!DrTeach_Step(&s,600,1,q));assert(s.status.error==4 && s.stop);
    make(5,17,0,0,0,0);assert(feed(&s)==5 && s.resume && s.stop);
    ready(&s);make(2,17,0,0,0,0);assert(feed(&s)==2);
    make(1,17,0,0,0,0);assert(feed(&s)==6 && s.status.accepted==0); /* Retry BEGIN keeps queue. */
    make(2,17,1,20,1000,2);assert(feed(&s)==2);make(2,17,2,40,2000,1);assert(feed(&s)==2);
    make(3,17,0,0,0,0);assert(feed(&s)==3);(void)DrTeach_Step(&s,20,1,q);
    assert(DrTeach_Step(&s,40,1,q));DrTeach_AcceptStep(&s,40);
    assert(DrTeach_Step(&s,60,1,q));DrTeach_AcceptStep(&s,60);
    assert(s.status.state==DR_TEACH_AT_START && s.status.ms==20);
    assert(!DrTeach_Step(&s,10000,1,q) && s.status.ms==20);
    DrTeach_ReleaseStart(&s,10000);assert(s.status.ms==40);
    assert(DrTeach_Step(&s,10020,1,q));DrTeach_AcceptStep(&s,10020);assert(s.status.state==DR_TEACH_HOLD);
    puts("teach stream: CRC, session, duplicates, interpolation, queue, hold, underflow and freeze pass");return 0;
}
