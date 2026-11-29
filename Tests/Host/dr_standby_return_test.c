#include "dr_standby_return.h"
#include "dr_standby_limits.h"

#include <math.h>
#include <stdio.h>

static int failures;
static const dr_standby_config_t config = {
    .target_deg = {STANDBY_ANGLES}, .speed_limit_deg_s = STANDBY_SPEED_DEG_S, .axis_timeout_ms = 1000u
};
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); ++failures; } } while (0)

static dr_standby_feedback_t feedback(float offset)
{
    dr_standby_feedback_t f = {.fresh_valid_mask=0x3fu,.path_ready=1u};
    uint8_t i;
    for (i=0u;i<6u;++i) f.angle_deg[i]=config.target_deg[i]+offset;
    return f;
}

static void test_pair_order_and_wait(void)
{
    dr_standby_return_t c;
    dr_standby_feedback_t f=feedback(10.0f);
    dr_standby_plan_t p;
    uint8_t i;
    uint32_t now=3410u;
    DrStandbyReturn_Init(&c,0u,&config);
    p=DrStandbyReturn_Update(&c,2999u,&f);
    CHECK(p.state==DR_STANDBY_WAIT_START && p.target_mask==0u);
    p=DrStandbyReturn_Update(&c,3000u,&f);
    CHECK(p.state==DR_STANDBY_APPROACH && p.target_mask==DR_STANDBY_PAIR_MASK);
    CHECK(fabsf(p.speed_limit_rpm-25.0f/6.0f)<0.00001f);
    f.angle_deg[1]=config.target_deg[1];
    p=DrStandbyReturn_Update(&c,3002u,&f);
    CHECK(p.state==DR_STANDBY_APPROACH && p.target_mask==DR_STANDBY_PAIR_MASK && c.completed_mask==0u);
    f.angle_deg[2]=config.target_deg[2]+3.001f;
    CHECK(DrStandbyReturn_Update(&c,3003u,&f).target_mask==DR_STANDBY_PAIR_MASK);
    f.angle_deg[2]=config.target_deg[2]+3.0f;
    f.segment_in_progress=1u;
    CHECK(DrStandbyReturn_Update(&c,3004u,&f).target_mask==DR_STANDBY_PAIR_MASK);
    f.segment_in_progress=0u;
    p=DrStandbyReturn_Update(&c,3010u,&f);
    CHECK(p.state==DR_STANDBY_PAUSE_AFTER_PAIR && p.target_mask==0u && c.completed_mask==0x06u);
    CHECK(DrStandbyReturn_Update(&c,3409u,&f).state==DR_STANDBY_PAUSE_AFTER_PAIR);
    p=DrStandbyReturn_Update(&c,now++,&f);
    CHECK(p.state==DR_STANDBY_APPROACH && p.target_mask==DR_STANDBY_REST_MASK);
    CHECK(c.j6_target_resolved==1u);
    for(i=0u;i<6u;++i)
    {
        if ((DR_STANDBY_REST_MASK & (1u<<i)) == 0u) continue;
        f.angle_deg[i]=config.target_deg[i];
        p=DrStandbyReturn_Update(&c,now++,&f);
        CHECK(i==5u ? p.state==DR_STANDBY_DONE : p.target_mask==DR_STANDBY_REST_MASK);
    }
    CHECK(c.state==DR_STANDBY_DONE && c.completed_mask==0x3fu);
    CHECK(DrStandbyReturn_Update(&c,now,&f).state==DR_STANDBY_DONE);
}

static void test_guards(void)
{
    dr_standby_return_t c;
    dr_standby_config_t cfg=config;
    dr_standby_feedback_t f=feedback(10.0f);
    DrStandbyReturn_Init(&c,0u,&cfg);
    f.path_ready=0u;
    CHECK(DrStandbyReturn_Update(&c,3000u,&f).state==DR_STANDBY_WAIT_START);
    f.path_ready=1u;f.fresh_valid_mask=0x1fu;
    CHECK(DrStandbyReturn_Update(&c,3001u,&f).state==DR_STANDBY_WAIT_START);
    f.fresh_valid_mask=0x3fu;f.angle_deg[1]=config.target_deg[1]+360.0f;
    CHECK(DrStandbyReturn_Update(&c,3002u,&f).target_mask==0x06u);
    CHECK(c.config.target_deg[1]==config.target_deg[1]);
    f.fresh_valid_mask=0x1fu;
    CHECK(DrStandbyReturn_Update(&c,3003u,&f).state==DR_STANDBY_ABORTED);
    CHECK(c.abort_reason==DR_STANDBY_REASON_FEEDBACK && c.abort_can_id==6u);
    f.fresh_valid_mask=0x3fu;
    CHECK(DrStandbyReturn_Update(&c,3004u,&f).state==DR_STANDBY_ABORTED);
    DrStandbyReturn_Init(&c,UINT32_MAX-1999u,&cfg);
    CHECK(DrStandbyReturn_Update(&c,999u,&f).state==DR_STANDBY_WAIT_START);
    CHECK(DrStandbyReturn_Update(&c,1000u,&f).target_mask==0x06u);
    CHECK(DrStandbyReturn_Update(&c,1999u,&f).target_mask==0x06u);
    CHECK(DrStandbyReturn_Update(&c,2000u,&f).state==DR_STANDBY_ABORTED);
    CHECK(c.abort_reason==DR_STANDBY_REASON_AXIS_TIMEOUT && c.abort_can_id==2u);
    f=feedback(0.0f);
    DrStandbyReturn_Init(&c,0u,&cfg);
    CHECK(DrStandbyReturn_Update(&c,3000u,&f).state==DR_STANDBY_PAUSE_AFTER_PAIR);
    f.angle_deg[1]+=3.001f;
    CHECK(DrStandbyReturn_Update(&c,3002u,&f).state==DR_STANDBY_ABORTED);
    CHECK(c.abort_reason==DR_STANDBY_REASON_DRIFT && c.abort_can_id==2u);
    f=feedback(10.0f);f.stop_requested=1u;
    DrStandbyReturn_Init(&c,0u,&cfg);
    CHECK(DrStandbyReturn_Update(&c,3000u,&f).state==DR_STANDBY_ABORTED && c.abort_reason==DR_STANDBY_REASON_STOP);
    f.stop_requested=0u;
    DrStandbyReturn_Init(&c,0u,&cfg);
    CHECK(DrStandbyReturn_Update(&c,3000u,&f).target_mask==0x06u);
    f.speed_rpm[0]=5.2f; /* Logged 31.2 deg/s spike is inside the new margin. */
    CHECK(DrStandbyReturn_Update(&c,3002u,&f).target_mask==0x06u);
    f.speed_rpm[0]=-DR_STANDBY_SPEED_ABORT_RPM;
    CHECK(DrStandbyReturn_Update(&c,3003u,&f).target_mask==0x06u);
    f.speed_rpm[0]=-5.42f; /* 32.52 deg/s is outside 25 * 1.30. */
#if DR_STANDBY_SPEED_ABORT_ENABLED != 0
    CHECK(DrStandbyReturn_Update(&c,3004u,&f).state==DR_STANDBY_ABORTED);
    CHECK(c.abort_reason==DR_STANDBY_REASON_SPEED && c.abort_can_id==1u);
    f.speed_rpm[0]=0.0f;
    (void)DrStandbyReturn_Update(&c,3006u,&f);
    CHECK(c.abort_reason==DR_STANDBY_REASON_SPEED);
#else
    CHECK(DrStandbyReturn_Update(&c,3004u,&f).target_mask==0x06u);
    f.speed_rpm[2]=-5.46f; /* Actual latest J3 reading must no longer stop return. */
    CHECK(DrStandbyReturn_Update(&c,3006u,&f).target_mask==0x06u);
    f.speed_rpm[0]=327.67f;
    CHECK(DrStandbyReturn_Update(&c,3008u,&f).target_mask==0x06u);
    f.speed_rpm[0]=NAN;
    CHECK(DrStandbyReturn_Update(&c,3010u,&f).state==DR_STANDBY_ABORTED);
    CHECK(c.abort_reason==DR_STANDBY_REASON_NONFINITE && c.abort_can_id==1u);
    f.speed_rpm[0]=f.speed_rpm[2]=0.0f;
#endif
    f.angle_deg[5]=NAN;
    DrStandbyReturn_Init(&c,0u,&cfg);
    CHECK(DrStandbyReturn_Update(&c,3000u,&f).state==DR_STANDBY_WAIT_START);
    cfg.axis_timeout_ms=0u;
    DrStandbyReturn_Init(&c,0u,&cfg);
    CHECK(c.state==DR_STANDBY_ABORTED);
    cfg=config;cfg.speed_limit_deg_s=25.01f;
    DrStandbyReturn_Init(&c,0u,&cfg);
    CHECK(c.state==DR_STANDBY_ABORTED && c.abort_reason==DR_STANDBY_REASON_CONFIG);
}

static void test_j6_nearest(void)
{
    const float offsets[]={720,-720,710,-710,180,-180};
    const float moves[]={0,0,10,-10,180,180};
    unsigned i;
    for(i=0;i<6;++i)
    {
        dr_standby_return_t c;
        dr_standby_config_t cfg=config;
        dr_standby_feedback_t f=feedback(0.0f);
        dr_standby_plan_t p;
        float from, selected;
        if(fabsf(offsets[i])==180.0f)cfg.target_deg[5]=0.0f;
        f.angle_deg[5]=cfg.target_deg[5];
        DrStandbyReturn_Init(&c,0u,&cfg);
        (void)DrStandbyReturn_Update(&c,3000u,&f);
        CHECK(c.j6_target_resolved==0u);
        from=cfg.target_deg[5]+offsets[i];f.angle_deg[5]=from;
        p=DrStandbyReturn_Update(&c,3400u,&f);
        selected=c.config.target_deg[5];
        CHECK(c.j6_target_resolved==1u && fabsf(selected-from-moves[i])<0.001f);
        CHECK(c.config.target_deg[0]==config.target_deg[0] && c.config.target_deg[1]==config.target_deg[1]);
        if(fabsf(moves[i])>DR_STANDBY_TARGET_TOLERANCE_DEG)
        {
            CHECK(p.target_mask==DR_STANDBY_REST_MASK);
            f.angle_deg[5]+=360.0f;
            CHECK(DrStandbyReturn_Update(&c,3408u,&f).target_mask==DR_STANDBY_REST_MASK);
            CHECK(c.config.target_deg[5]==selected);
            f.angle_deg[5]=selected;
            CHECK(DrStandbyReturn_Update(&c,3410u,&f).state==DR_STANDBY_DONE);
        }
        else CHECK(p.state==DR_STANDBY_DONE && p.target_mask==0u);
    }
}

static void test_continuous_trajectory(void)
{
    dr_standby_trajectory_t t;
    float start[6]={0},target[6]={0,30,-60,0,0,0};
    float q[6],v[6],previous_q[6]={0},previous_v[6]={0};
    uint8_t done;
    unsigned i,j;
    CHECK(DrStandbyTrajectory_Init(&t,0x06u,start,target,25.0f,15.0f)==1u);
    CHECK(DrStandbyTrajectory_Sample(&t,0,q,v,&done)==1u && done==0u && v[1]==0 && v[2]==0);
    for(i=1u;i*0.01f<t.total_s;++i)
    {
        CHECK(DrStandbyTrajectory_Sample(&t,i*0.01f,q,v,&done)==1u && done==0u);
        CHECK(q[1]>=previous_q[1] && q[2]<=previous_q[2]);
        CHECK(fabsf(q[1]/30.0f-q[2]/-60.0f)<0.00001f);
        CHECK(v[1]>0.0f && v[2]<0.0f); /* No mid-path stop or waypoint dwell. */
        for(j=0u;j<6u;++j)
        {
            CHECK(fabsf(v[j])<=25.0001f);
            CHECK(fabsf(v[j]-previous_v[j])<=15.01f*0.01f);
            previous_v[j]=v[j];previous_q[j]=q[j];
        }
    }
    CHECK(DrStandbyTrajectory_Sample(&t,t.total_s,q,v,&done)==1u && done==1u);
    CHECK(q[1]==30.0f && q[2]==-60.0f && v[1]==0.0f && v[2]==0.0f);
    CHECK(DrStandbyTrajectory_Sample(&t,t.total_s+10.0f,q,v,&done)==1u && q[2]==-60.0f);
    CHECK(DrStandbyTrajectory_Sample(&t,NAN,q,v,&done)==0u);
    target[2]=-1.0f;target[1]=0.5f;
    CHECK(DrStandbyTrajectory_Init(&t,0x06u,start,target,25.0f,15.0f)==1u);
    CHECK(t.cruise_deg_s<25.0f); /* A short move has a triangular speed profile. */
    CHECK(DrStandbyTrajectory_Sample(&t,t.total_s*0.5f,q,v,&done)==1u && v[2]<0.0f);
    target[1]=target[2]=0;
    CHECK(DrStandbyTrajectory_Init(&t,0x06u,start,target,25.0f,15.0f)==1u);
    CHECK(DrStandbyTrajectory_Sample(&t,0,q,v,&done)==1u && done==1u && v[2]==0);
    CHECK(DrStandbyTrajectory_Init(&t,0,start,target,25.0f,15.0f)==0u);
    CHECK(DrStandbyTrajectory_Init(&t,6,start,target,25.1f,15.0f)==0u);
    target[2]=NAN;
    CHECK(DrStandbyTrajectory_Init(&t,6,start,target,25.0f,15.0f)==0u);
    target[0]=30.0f;target[1]=target[2]=0.0f;
    target[3]=-60.0f;target[4]=15.0f;target[5]=90.0f;
    CHECK(DrStandbyTrajectory_Init(&t,DR_STANDBY_REST_MASK,start,target,25.0f,15.0f)==1u);
    CHECK(DrStandbyTrajectory_Sample(&t,t.total_s*0.5f,q,v,&done)==1u && done==0u);
    CHECK(fabsf(q[0]/30.0f-q[3]/-60.0f)<0.00001f);
    CHECK(fabsf(q[4]/15.0f-q[5]/90.0f)<0.00001f);
    CHECK(fabsf(q[0]/30.0f-q[5]/90.0f)<0.00001f);
    CHECK(DrStandbyTrajectory_Sample(&t,t.total_s,q,v,&done)==1u && done==1u);
    CHECK(q[0]==30.0f && q[3]==-60.0f && q[4]==15.0f && q[5]==90.0f);
}

static void test_j6_verified_range(void)
{
    float target=0;
    CHECK(DrStandby_SelectEquivalent(-108,72.001f,0,0,0,&target)==1u && target==252.0f);
    CHECK(DrStandby_SelectEquivalent(-108,72.001f,1,-180,180,&target)==1u && target==-108.0f);
    CHECK(DrStandby_SelectEquivalent(-108,792.001f,1,540,900,&target)==1u && target==612.0f);
    CHECK(DrStandby_SelectEquivalent(-108,72.001f,1,0,180,&target)==0u);
    CHECK(DrStandby_SelectEquivalent(-108,72.001f,1,-108,-108,&target)==1u && target==-108.0f);
    CHECK(DrStandby_SelectEquivalent(-108,72.001f,1,180,-180,&target)==0u);
    CHECK(DrStandby_SelectEquivalent(-108,72.001f,1,NAN,180,&target)==0u);
    CHECK(DrStandby_SelectEquivalent(INFINITY,0,0,0,0,&target)==0u);
    CHECK(DrStandby_SelectEquivalent(-108,INFINITY,0,0,0,&target)==0u);
    CHECK(DrStandby_SelectEquivalent(-108,0,0,0,0,NULL)==0u);
}

int main(void)
{
    test_pair_order_and_wait();
    test_guards();
    test_j6_nearest();
    test_j6_verified_range();
    test_continuous_trajectory();
    return failures==0?0:1;
}
