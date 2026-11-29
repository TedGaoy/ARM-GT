#include "dr_arm_feedback_gateway.h"

#include "dr_arm_model.h"
#include "dr_mechanical_user_config.h"

#include <stddef.h>
#include <string.h>

void DrArmFeedbackGateway_Capture(uint32_t now_ms,uint32_t cycle_count,
                                  uint32_t missed_deadlines,
                                  dr_arm_diagnostics_snapshot_t *snapshot)
{
    dr_motor_service_status_t status;
    uint8_t i;
    if(snapshot==NULL)return;
    memset(snapshot,0,sizeof(*snapshot));
    DrMotorService_GetStatus(now_ms,&status);
    snapshot->timestamp_ms=now_ms;
    snapshot->cycle_count=cycle_count;
    snapshot->missed_deadlines=missed_deadlines;
    snapshot->control_mode=(uint8_t)DR_ARM_CTRL_DISABLED;
    snapshot->online_mask=status.online_mask;
    snapshot->valid_mask=status.valid_mask;
    snapshot->setup_done_mask=status.setup_done_mask;
    snapshot->setup_unverified_mask=status.setup_unverified_mask;
    snapshot->mechanical_ready_mask=DrMechanicalUserConfig_ReadyMask();
    snapshot->model_ready=DrArmModel_IsParametersReady();
    snapshot->torque_ready=DrMechanicalUserConfig_TorqueReadyMask()==0x3fu;
    snapshot->can=status.can;
    for(i=0u;i<DR_ARM_JOINT_COUNT;++i)
        (void)DrMotorService_GetNativeState((dr_motor_service_slot_t)i,now_ms,&snapshot->joint[i]);
}
