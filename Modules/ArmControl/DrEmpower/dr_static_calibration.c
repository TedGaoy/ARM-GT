#include "dr_static_calibration.h"
#include "dr_static_calibration_config.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void nominal(dr_static_calibration_t *c)
{
    const uint8_t slots[3]={1u,2u,4u};
    uint8_t i;
    for(i=0u;i<3u;++i)c->status.nominal_deg[i]=c->base_deg[slots[i]];
    if(c->status.pose!=0u)
    {
        const uint8_t group=(uint8_t)((c->status.pose-1u)/2u);
        const float delta=group==2u?20.0f:10.0f;
        c->status.nominal_deg[group]+=(c->status.pose&1u)!=0u?-delta:delta;
    }
}

static uint8_t waypoint(dr_static_calibration_t *c, uint8_t phase, float out[6])
{
    uint8_t i;
    const uint8_t slots[3]={1u,2u,4u};
    memcpy(out,c->base_deg,sizeof(c->base_deg));
    nominal(c);
    if(phase!=DR_SC_RETURN)
        for(i=0u;i<3u;++i)
            out[slots[i]]=c->status.nominal_deg[i]-(phase==DR_SC_LEAD?
                (float)c->status.direction*DR_SC_APPROACH_DEG:0.0f);
    c->status.phase=phase;
    c->waiting_motion=1u;c->saw_motion=c->timing=0u;
    return 1u;
}

void DrStaticCalibration_Init(dr_static_calibration_t *c, const float base[6])
{
    uint8_t i;
    if(c==NULL)return;
    memset(c,0,sizeof(*c));c->status.phase=DR_SC_ABORT;
    if(base==NULL)return;
    for(i=0u;i<6u;++i)if(!isfinite(base[i]))return;
    memcpy(c->base_deg,base,sizeof(c->base_deg));
    c->configured=1u;c->status.phase=DR_SC_HOME;c->status.direction=1;
    nominal(c);
}

uint8_t DrStaticCalibration_Update(dr_static_calibration_t *c,uint32_t now,
                                  uint8_t holding,uint8_t aborted,float out[6])
{
    if(c==NULL || out==NULL || c->configured==0u)return 0u;
    if(aborted!=0u)c->status.phase=DR_SC_ABORT;
    if(c->status.phase==DR_SC_DONE || c->status.phase==DR_SC_ABORT)return 0u;
    if(c->waiting_motion!=0u)
    {
        if(holding==0u)c->saw_motion=1u;
        if(holding==0u || c->saw_motion==0u)return 0u;
        c->waiting_motion=0u;
    }
    if(holding==0u)
    {
        c->timing=0u;
        if(c->status.phase==DR_SC_SAMPLE)c->status.phase=DR_SC_SETTLE;
        return 0u;
    }
    if(c->timing==0u){c->hold_ms=now;c->timing=1u;}
    switch(c->status.phase)
    {
    case DR_SC_HOME:
        if((uint32_t)(now-c->hold_ms)>=DR_SC_HOME_MS)return waypoint(c,DR_SC_LEAD,out);
        break;
    case DR_SC_LEAD: return waypoint(c,DR_SC_APPROACH,out);
    case DR_SC_APPROACH: c->status.phase=DR_SC_SETTLE;c->hold_ms=now;break;
    case DR_SC_SETTLE:
        if((uint32_t)(now-c->hold_ms)>=DR_SC_SETTLE_MS)
        {c->status.phase=DR_SC_SAMPLE;c->hold_ms=now;++c->status.window;}
        break;
    case DR_SC_SAMPLE:
        if((uint32_t)(now-c->hold_ms)>=DR_SC_SAMPLE_MS)
        {
            c->status.done_window=c->status.window;++c->status.completed;
            if(c->status.direction==1)c->status.direction=-1;
            else {c->status.direction=1;++c->status.pose;}
            if(c->status.pose>=DR_SC_POSE_COUNT)
            {c->status.pose=0u;return waypoint(c,DR_SC_RETURN,out);}
            return waypoint(c,DR_SC_LEAD,out);
        }
        break;
    case DR_SC_RETURN: c->status.phase=DR_SC_DONE;break;
    default: c->status.phase=DR_SC_ABORT;break;
    }
    return 0u;
}
