#include "dr_static_calibration.h"
#include "dr_static_calibration_config.h"
#include <math.h>
#include <stdio.h>

static int failures;
#define CHECK(x) do{if(!(x)){fprintf(stderr,"%d: %s\n",__LINE__,#x);++failures;}}while(0)
static const float base[6]={167.653f,163.0f,104.799f,76.384f,67.05f,-108.0f};

static void run_round(uint32_t start)
{
    dr_static_calibration_t c;
    uint32_t now=start,steps;
    uint8_t moves=0u;
    float target[6];
    DrStaticCalibration_Init(&c,base);
    CHECK(!DrStaticCalibration_Update(&c,now,1u,0u,target));
    for(steps=0u;steps<100000u;++steps)
    {
        const uint8_t changed=DrStaticCalibration_Update(&c,now,1u,0u,target);
        if(changed)
        {
            ++moves;
            CHECK(target[0]==base[0] && target[3]==base[3] && target[5]==base[5]);
            if(c.status.phase==DR_SC_LEAD)
                CHECK(fabsf(target[1]-(c.status.nominal_deg[0]-8.0f*(float)c.status.direction))<0.0001f);
            CHECK(!DrStaticCalibration_Update(&c,now+1u,1u,0u,target)); /* Stale HOLD cannot consume a waypoint. */
            CHECK(!DrStaticCalibration_Update(&c,now+2u,0u,0u,target));
        }
        now+=10u;
        if(c.status.phase==DR_SC_DONE)break;
    }
    CHECK(c.status.phase==DR_SC_DONE && c.status.completed==14u && c.status.window==14u && moves==29u);
    CHECK(!DrStaticCalibration_Update(&c,now+100000u,1u,0u,target));
}

int main(void)
{
    dr_static_calibration_t c;
    float out[6],bad[6]={0,0,NAN,0,0,0};
    uint32_t now;
    DrStaticCalibration_Init(&c,bad);CHECK(!c.configured && c.status.phase==DR_SC_ABORT);
    DrStaticCalibration_Init(&c,NULL);CHECK(!c.configured);
    run_round(0u);run_round(UINT32_MAX-3000u);
    DrStaticCalibration_Init(&c,base);
    for(now=0u;now<10000u;now+=10u)
    {
        if(DrStaticCalibration_Update(&c,now,1u,0u,out))
            (void)DrStaticCalibration_Update(&c,now+1u,0u,0u,out);
        if(c.status.phase==DR_SC_SAMPLE)break;
    }
    CHECK(c.status.window==1u);
    (void)DrStaticCalibration_Update(&c,now+1u,0u,0u,out);
    CHECK(c.status.phase==DR_SC_SETTLE && c.status.completed==0u);
    (void)DrStaticCalibration_Update(&c,now+2u,1u,0u,out);
    (void)DrStaticCalibration_Update(&c,now+1002u,1u,0u,out);
    CHECK(c.status.window==2u && c.status.done_window==0u);
    (void)DrStaticCalibration_Update(&c,now+1003u,1u,1u,out);
    CHECK(c.status.phase==DR_SC_ABORT && !DrStaticCalibration_Update(&c,now+100000u,1u,0u,out));
    return failures?1:0;
}
