#include "dr_telemetry_format.h"

#include "self_ctrl_app_config.h"
#include "dr_standby_limits.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#if SELF_CTRL_STATIC_CALIBRATION != 0
#include "dr_alignment_generated.h"
#endif

static uint8_t append(char *buffer,size_t capacity,size_t *used,const char *format,...)
{
    int written; va_list args;
    if((buffer==NULL)||(used==NULL)||(*used>=capacity))return 0u;
    va_start(args,format); written=vsnprintf(&buffer[*used],capacity-*used,format,args); va_end(args);
    if((written<0)||((size_t)written>=capacity-*used))return 0u;
    *used+=(size_t)written; return 1u;
}

static uint8_t milli(float value,int32_t *out)
{
    float scaled;
    if((out==NULL)||(!isfinite(value)))return 0u;
    scaled=value*1000.0f;
    if((scaled>2147483520.0f)||(scaled<-2147483520.0f))return 0u;
    *out=(int32_t)((scaled>=0.0f)?(scaled+0.5f):(scaled-0.5f)); return 1u;
}

static const char *mode_name(uint8_t mode)
{
    switch (mode)
    {
    case DR_ARM_CTRL_GRAVITY_PRELOAD: return "GC_PRELOAD";
    case DR_ARM_CTRL_GRAVITY_ACTIVE: return "GC_ACTIVE";
    case DR_ARM_CTRL_GRAVITY_EXIT: return "GC_EXIT";
    case DR_ARM_CTRL_GRAVITY_HOLD: return "GC_HOLD";
    case DR_ARM_CTRL_GRAVITY_FAULT: return "GC_FAULT";
    case DR_ARM_CTRL_STANDBY_WAIT: return "STBY_WAIT";
    case DR_ARM_CTRL_STANDBY_RETURN: return "STBY_J1456";
    case DR_ARM_CTRL_STANDBY_PAIR_WAIT: return "STBY_J23_WAIT";
    case DR_ARM_CTRL_STANDBY_PAIR: return "STBY_J23";
    case DR_ARM_CTRL_STANDBY_HOLD: return "STBY_HOLD";
    case DR_ARM_CTRL_STANDBY_HOLD_WAIT: return "STBY_HOLD_WAIT";
    case DR_ARM_CTRL_STANDBY_ABORT: return "STBY_ABORT";
    default: return "DISABLED";
    }
}

static const char *stop_name(uint8_t state)
{
    switch (state)
    {
    case DR_STANDBY_STOP_BUSY: return "BUSY";
    case DR_STANDBY_STOP_FAILED: return "FAILED";
    case DR_STANDBY_STOP_QUEUED: return "QUEUED";
    case DR_STANDBY_STOP_TRANSMITTED: return "CAN_OK";
    case DR_STANDBY_STOP_UNCONFIRMED: return "UNCONFIRMED";
    default: return "NONE";
    }
}

static const char *reason_name(dr_standby_reason_t reason)
{
    switch (reason)
    {
    case DR_STANDBY_REASON_NONE: return "NONE";
    case DR_STANDBY_REASON_CONFIG: return "CONFIG";
    case DR_STANDBY_REASON_STOP: return "STOP";
    case DR_STANDBY_REASON_FEEDBACK: return "FEEDBACK";
    case DR_STANDBY_REASON_PATH: return "PATH";
    case DR_STANDBY_REASON_NONFINITE: return "NONFINITE";
    case DR_STANDBY_REASON_SPEED: return "SPEED";
    case DR_STANDBY_REASON_STEP: return "STEP";
    case DR_STANDBY_REASON_DRIFT: return "DRIFT";
    case DR_STANDBY_REASON_AXIS_TIMEOUT: return "AXIS_TIMEOUT";
    case DR_STANDBY_REASON_SEGMENT_TIMEOUT: return "SEGMENT_TIMEOUT";
    case DR_STANDBY_REASON_SEGMENT_TRAVEL: return "SEGMENT_TRAVEL";
    case DR_STANDBY_REASON_SEND: return "SEND";
    case DR_STANDBY_REASON_BUS_OFF: return "BUS_OFF";
    case DR_STANDBY_REASON_ID: return "ID";
    case DR_STANDBY_REASON_ENCODER: return "ENCODER";
    case DR_STANDBY_REASON_RANGE: return "RANGE";
    default: return "UNKNOWN";
    }
}

static uint8_t can_detail(const bsp_can_stats_t *c, char *b, size_t cap, size_t *used)
{
    return append(b,cap,used,"CAN_HW arb=%lu terr=%lu cancel=%lu first_id=%lX tsr=%08lX esr=%08lX\r\n",
        (unsigned long)c->tx_arbitration_lost,(unsigned long)c->tx_bus_error,
        (unsigned long)c->tx_cancelled,(unsigned long)c->first_fail_id,
        (unsigned long)c->first_fail_tsr,(unsigned long)c->first_fail_esr);
}

#if SELF_CTRL_STANDBY_RETURN != 0
static uint8_t append_limits(const dr_arm_diagnostics_snapshot_t *s,char *b,size_t cap,size_t *used)
{
    const dr_motor_angle_range_t *a=&s->j12_range[0],*c=&s->j12_range[1];
    int32_t lo1,hi1,lo2,hi2;
    if(!milli(a->min_deg,&lo1)||!milli(a->max_deg,&hi1)||!milli(c->min_deg,&lo2)||!milli(c->max_deg,&hi2))return 0u;
    return append(b,cap,used,"LIMITS j1=%u/%u/%u/%u/%u/%u/%ld/%ld j2=%u/%u/%u/%u/%u/%u/%ld/%ld\r\n",
        a->state,a->phase,a->error,a->config_enabled,a->runtime_enabled,a->write_mask,(long)lo1,(long)hi1,
        c->state,c->phase,c->error,c->config_enabled,c->runtime_enabled,c->write_mask,(long)lo2,(long)hi2);
}
#endif

#if SELF_CTRL_DIRECTION_PROBE != 0
static const char *direction_stage_name(uint8_t stage)
{
    static const char *const names[] = {"HOME","J1_OUT","J1_BACK","J4_OUT","J4_BACK",
                                       "J5_OUT","J5_BACK","J6_OUT","J6_BACK","DONE"};
    return stage < sizeof(names) / sizeof(names[0]) ? names[stage] : "INVALID";
}
#endif

size_t DrTelemetry_FormatPose(const dr_arm_diagnostics_snapshot_t *s, char *b, size_t cap)
{
    int32_t angle[6];
    uint32_t age = 0u;
    uint8_t i;
    size_t used = 0u;
    if (s == NULL || b == NULL || cap == 0u) return 0u;
    for (i = 0u; i < 6u; ++i)
    {
        const dr_motor_native_state_t *j = &s->joint[i];
        if (j->valid == 0u || j->can_id != i + 1u || !milli(j->angle_deg, &angle[i])) return 0u;
        if (j->feedback_age_ms > age) age = j->feedback_age_ms;
    }
    if (!append(b,cap,&used,"P3 seq=%lu ms=%lu mode=%s on=%02X valid=%02X set=%02X age=%lu mdeg=%ld,%ld,%ld,%ld,%ld,%ld\r\n",
        (unsigned long)s->seq,(unsigned long)s->timestamp_ms,mode_name(s->control_mode),
        s->online_mask,s->valid_mask,s->setup_done_mask,(unsigned long)age,
        (long)angle[0],(long)angle[1],(long)angle[2],(long)angle[3],(long)angle[4],(long)angle[5])) return 0u;
    return used;
}

size_t DrTelemetry_Format(const dr_arm_diagnostics_snapshot_t *s,const bsp_uart_stats_t *u,
                          char *b,size_t cap)
{
    size_t used=0u; uint8_t i;
    int32_t command_target = 0;
    const char *profile = SELF_CTRL_STATIC_CALIBRATION != 0 ? "static1" :
                         SELF_CTRL_GRAVITY_OUTPUT != 0 ? "teach3" :
                         SELF_CTRL_DIRECTION_PROBE != 0 ? "directionQ" :
                         SELF_CTRL_MODEL_OBSERVER != 0 ? "model163" :
                         SELF_CTRL_POSE_CAPTURE != 0 ? "capture" :
                          (SELF_CTRL_STANDBY_RETURN != 0 ?
                           (DR_STANDBY_SPEED_ABORT_ENABLED != 0 ? "standbyQS" : "standbyQ") : "observe");
    if((s==NULL)||(u==NULL)||(b==NULL)||(cap==0u))return 0u;
    (void)milli(s->command_target_deg, &command_target);
    if(!append(b,cap,&used,"SC%u %s seq=%lu ms=%lu mode=%s on=%02X valid=%02X set=%02X bad=%02X hold=%02X axes=%02X cmd=%u/%ld miss=%lu bo=%u"
#if SELF_CTRL_DIRECTION_PROBE != 0
       " dir=%s"
#endif
       "\r\n",
       SELF_CTRL_TELEMETRY_PROTOCOL_VERSION,profile,(unsigned long)s->seq,(unsigned long)s->timestamp_ms,
       mode_name(s->control_mode),s->online_mask,s->valid_mask,s->setup_done_mask,s->setup_unverified_mask,
       s->position_hold_mask,s->active_axis_mask,s->command_can_id,(long)command_target,
       (unsigned long)s->missed_deadlines,s->can.bus_off
#if SELF_CTRL_DIRECTION_PROBE != 0
       ,direction_stage_name(s->direction_probe_stage)
#endif
       ))return 0u;
#if SELF_CTRL_STATIC_CALIBRATION != 0
    if(s->standby_abort.reason==DR_STANDBY_REASON_NONE)
    {
        const dr_static_cal_status_t *c=&s->static_cal;
        if(s->timestamp_ms%2000u>=1000u && s->timestamp_ms%2000u<1200u && c->phase!=DR_SC_SAMPLE)
        {
            if(!append_limits(s,b,cap,&used))return 0u;
            return used;
        }
        if(s->timestamp_ms%2000u<200u && c->phase!=DR_SC_SAMPLE)
        {
            for(i=0u;i<3u;++i)
            {
                uint32_t bits[4];
                const dr_motor_info_t *info=&s->motor_info[i];
                memcpy(bits,info->values,sizeof(bits));
                if(!append(b,cap,&used,"INFO id=%u state=%u err=%u valid=%02X bits=%08lX,%08lX,%08lX,%08lX\r\n",
                    info->can_id,info->state,info->error,info->valid_mask,
                    (unsigned long)bits[0],(unsigned long)bits[1],(unsigned long)bits[2],(unsigned long)bits[3]))return 0u;
            }
            return used;
        }
        {
            int32_t target[3],g[6]={0};
            uint8_t valid=s->model_observer.result==DR_MODEL_OBSERVE_OK;
            for(i=0u;i<3u;++i)if(!milli(c->nominal_deg[i],&target[i]))return 0u;
            for(i=0u;i<6u;++i)if(!milli(s->model_observer.model_compensation_nm[i],&g[i]))valid=0u;
            if(!append(b,cap,&used,"CAL p=%u d=%d s=%u w=%lu done=%lu n=%u target=%ld,%ld,%ld model=%u sign=%02X ",
                c->pose,(int)c->direction,c->phase,(unsigned long)c->window,(unsigned long)c->done_window,c->completed,
                (long)target[0],(long)target[1],(long)target[2],valid,DR_MODEL_POSITION_SIGN_MASK))return 0u;
            if(valid!=0u)
            {
                if(!append(b,cap,&used,"g=%ld,%ld,%ld,%ld,%ld,%ld ",
                    (long)g[0],(long)g[1],(long)g[2],(long)g[3],(long)g[4],(long)g[5]))return 0u;
            }
            else if(!append(b,cap,&used,"g=NA "))return 0u;
            if(!append(b,cap,&used,"us=%lu stack=%lu/%lu fail=%lu\r\n",
                (unsigned long)s->model_compute_us,(unsigned long)s->control_stack_free_bytes,
                (unsigned long)s->telemetry_stack_free_bytes,(unsigned long)s->can.tx_failed))return 0u;
        }
        goto joint_rows;
    }
#endif
    if(!append(b,cap,&used,"CAN req=%lu q=%lu ok=%lu fail=%lu busy=%lu err=%lu pend=%u drop=%lu uart_err=%lu\r\n",
       (unsigned long)s->can.tx_requests,
       (unsigned long)s->can.tx_enqueued,(unsigned long)s->can.tx_completed,(unsigned long)s->can.tx_failed,
       (unsigned long)s->can.tx_busy,(unsigned long)s->can.tx_error,s->can.tx_in_flight != 0u ? 1u : 0u,
       (unsigned long)s->can.rx_overflow,(unsigned long)u->errors))return 0u;
    if (s->standby_abort.reason != DR_STANDBY_REASON_NONE)
    {
        const dr_standby_abort_snapshot_t *a = &s->standby_abort;
        int32_t angle = 0, speed = 0, target = 0;
        const uint8_t values_ok = a->can_id >= 1u && a->can_id <= DR_ARM_JOINT_COUNT &&
            milli(a->angle_deg, &angle) && milli(a->speed_rpm, &speed) && milli(a->target_deg, &target);
        /* Abort packet replaces live joint rows to keep the 768-byte/100-ms budget.
           These are FIRST-FAULT values, not the recovered current feedback. */
        if (!append(b,cap,&used,"STBY_ABORT reason=%s joint=%u active=%u at_ms=%lu age_ms=%lu values_ok=%u angle_mdeg=%ld speed_mrpm=%ld target_mdeg=%ld online=0x%02X valid=0x%02X setup=0x%02X send_result=%u stop=%s stop_tries=%u stop_axes=%02X stop_ok=%02X\r\n",
                    reason_name(a->reason), a->can_id, a->active_can_id,
                    (unsigned long)a->timestamp_ms, (unsigned long)a->feedback_age_ms, values_ok,
                    (long)angle, (long)speed, (long)target, a->online_mask, a->valid_mask, a->setup_mask,
                    a->send_result, stop_name(s->stop_state), s->stop_attempts,
                    s->stop_axis_mask, s->stop_can_ok_mask)) return 0u;
        if (!can_detail(&s->can,b,cap,&used)) return 0u;
        return used;
    }
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    if (s->gravity.state != DR_GC_WAIT &&
        (s->timestamp_ms % 1000u < 200u || s->gravity.state == DR_GC_FAULT))
    {
        const dr_gravity_runtime_diagnostics_t *g = &s->gravity;
        int32_t command[6] = {0}, model[6] = {0}, gain[6] = {0}, fault_value = 0;
        uint8_t numbers = 1u;
        const uint8_t fault_number = milli(g->fault_value,&fault_value);
        for (i=0u;i<6u;++i)
            if (!milli(g->command_native_nm[i],&command[i]) || !milli(g->model_nm[i],&model[i]) ||
                !milli(g->gravity_gain[i],&gain[i])) numbers=0u;
        if (!append(b,cap,&used,"GC state=%u req=%u can_torque=%02X pending=%02X sent=%02X cycles=%lu/%lu clamp=%02X rate=%02X exit=%u fault=%u joint=%u field=%u at_ms=%lu fv_ok=%u fv_milli=%ld stop_can=%02X stop_fail=%02X send=%u\r\n",
            (unsigned)g->state,g->requested,g->can_torque_mask,g->pending_mask,g->sent_mask,
            (unsigned long)g->cycles_requested,(unsigned long)g->cycles_completed,g->clamp_mask,g->rate_mask,
            (unsigned)g->exit_reason,(unsigned)g->fault_reason,g->fault_joint,g->fault_field,(unsigned long)g->fault_ms,
            fault_number,(long)fault_value,g->stop_sent_mask,g->stop_failed_mask,g->last_send_result)) return 0u;
        if (numbers != 0u &&
            (!append(b,cap,&used,"GC native_mNm=%ld,%ld,%ld,%ld,%ld,%ld\r\n",
                (long)command[0],(long)command[1],(long)command[2],(long)command[3],(long)command[4],(long)command[5]) ||
             !append(b,cap,&used,"GC model_mNm=%ld,%ld,%ld,%ld,%ld,%ld gain=%ld,%ld,%ld,%ld,%ld,%ld\r\n",
                (long)model[0],(long)model[1],(long)model[2],(long)model[3],(long)model[4],(long)model[5],
                (long)gain[0],(long)gain[1],(long)gain[2],(long)gain[3],(long)gain[4],(long)gain[5]))) return 0u;
        if (!append(b,cap,&used,"GC model_result=%u age_ms=%lu timing=%u us=%lu max_us=%lu stack_B=%lu/%lu\r\n",
            (unsigned)s->model_observer.result,(unsigned long)g->model_age_ms,s->model_timing_valid,
            (unsigned long)s->model_compute_us,(unsigned long)s->model_compute_max_us,
            (unsigned long)s->control_stack_free_bytes,(unsigned long)s->telemetry_stack_free_bytes)) return 0u;
        return used;
    }
#endif
    /* One diagnostic packet per second replaces joint rows. It does not add
     * bytes to every control log or change the control task's behavior. */
#if SELF_CTRL_STANDBY_RETURN != 0
    if (s->timestamp_ms % 1000u >= 400u && s->timestamp_ms % 1000u < 600u)
    {
        if(!append_limits(s,b,cap,&used))return 0u;
        return used;
    }
    if (s->timestamp_ms % 1000u < 100u)
    {
        const dr_motor_angle_range_t *r = &s->j6_range;
        int32_t lo=0,hi=0,clo=0,chi=0,rlo=0,rhi=0,target=0;
        const uint8_t ok=milli(r->min_deg,&lo)&&milli(r->max_deg,&hi)&&
            milli(r->config_min_deg,&clo)&&milli(r->config_max_deg,&chi)&&
            milli(r->runtime_min_deg,&rlo)&&milli(r->runtime_max_deg,&rhi)&&milli(s->j6_target_deg,&target);
        if (!append(b,cap,&used,"J6_RANGE state=%u phase=%u noecho=%lu key=%u tries=%u err=%u values_ok=%u cfg=%u/%ld/%ld run=%u/%ld/%ld use=%u/%ld/%ld target_mdeg=%ld\r\n",
            r->state,r->phase,(unsigned long)r->no_echo_replies,r->key,r->attempts,r->error,ok,r->config_enabled,(long)clo,(long)chi,
            r->runtime_enabled,(long)rlo,(long)rhi,r->limited,(long)lo,(long)hi,(long)target) ||
            !can_detail(&s->can,b,cap,&used)) return 0u;
        return used;
    }
#endif
    /* Model observation replaces one joint packet each second; it adds no
     * work or decisions to the motion owner. Units are explicitly model SI. */
#if SELF_CTRL_MODEL_OBSERVER != 0
    if (s->timestamp_ms % 1000u >= 100u && s->timestamp_ms % 1000u < 200u)
    {
        const dr_model_observer_output_t *m = &s->model_observer;
        int32_t q[6] = {0}, t[6] = {0};
        uint8_t values_ok = m->result == DR_MODEL_OBSERVE_OK;
        for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
            if (!milli(m->position_rad[i], &q[i]) || !milli(m->model_compensation_nm[i], &t[i]))
                values_ok = 0u;
        if (!append(b,cap,&used,"MODEL result=%u pos=%02X torque_ready=%u values_ok=%u timing=%u us=%lu max_us=%lu stack_free_B=%lu\r\n",
            (unsigned)m->result,m->position_mask,s->torque_ready,values_ok,s->model_timing_valid,
            (unsigned long)s->model_compute_us,(unsigned long)s->model_compute_max_us,
            (unsigned long)s->telemetry_stack_free_bytes)) return 0u;
        if (values_ok != 0u &&
            (!append(b,cap,&used,"MODEL q_mrad=%ld,%ld,%ld,%ld,%ld,%ld\r\n",
                 (long)q[0],(long)q[1],(long)q[2],(long)q[3],(long)q[4],(long)q[5]) ||
             !append(b,cap,&used,"MODEL compensation_mNm=%ld,%ld,%ld,%ld,%ld,%ld output=OFF\r\n",
                 (long)t[0],(long)t[1],(long)t[2],(long)t[3],(long)t[4],(long)t[5]))) return 0u;
        return used;
    }
#endif
#if SELF_CTRL_STATIC_CALIBRATION != 0
joint_rows:
#endif
    for(i=0u;i<DR_ARM_JOINT_COUNT;++i)
    {
        const dr_motor_native_state_t *j=&s->joint[i]; int32_t a=0,v=0,t=0;
        const uint8_t ok=(j->valid!=0u)&&milli(j->angle_deg,&a)&&milli(j->speed_rpm,&v)&&milli(j->torque_nm,&t);
        if(ok!=0u)
        {
            int32_t target=0;
            if(s->control_mode==DR_ARM_CTRL_STANDBY_PAIR && (i==1u || i==2u) &&
               milli(s->pair_target_deg[i-1u],&target))
            {
                if(!append(b,cap,&used,"J%u id=%u on=%u v=1 mdeg=%ld mrpm=%ld mNm=%ld age=%lu goal=%ld\r\n",
                   (unsigned)(i+1u),j->can_id,j->online,(long)a,(long)v,(long)t,
                   (unsigned long)j->feedback_age_ms,(long)target))return 0u;
            }
            else if(!append(b,cap,&used,"J%u id=%u on=%u v=1 mdeg=%ld mrpm=%ld mNm=%ld age=%lu\r\n",
               (unsigned)(i+1u),j->can_id,j->online,(long)a,(long)v,(long)t,
               (unsigned long)j->feedback_age_ms))return 0u;
        }
        else if(!append(b,cap,&used,"J%u id=%u on=%u v=0 mdeg=NA mrpm=NA mNm=NA age=NA\r\n",
                       (unsigned)(i+1u),j->can_id,j->online))return 0u;
    }
    return used;
}
