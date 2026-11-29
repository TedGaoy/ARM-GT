#ifndef DR_RUNTIME_USER_CONFIG_H
#define DR_RUNTIME_USER_CONFIG_H

#include "self_ctrl_app_config.h"

#define DR_CAN_BITRATE_BPS                      (1000000u)
#define DR_CAN_ID_FIRST                         (1u)
#define DR_CAN_ID_LAST                          (6u)
#define DR_FEEDBACK_PERIOD_MS                   (2u)
/* Standby and reassembly capture retain the user-approved 60 ms window. */
#if SELF_CTRL_STANDBY_RETURN != 0 || SELF_CTRL_POSE_CAPTURE != 0
#define DR_FEEDBACK_TIMEOUT_MS                  (60u)
#else
#define DR_FEEDBACK_TIMEOUT_MS                  (30u)
#endif
#define DR_ARM_TASK_PERIOD_MS                   (2u)
#define DR_MOTOR_SERVICE_SETUP_STEP_INTERVAL_MS (10u)
#define DR_MOTOR_SERVICE_SETUP_FEEDBACK_WAIT_MS (50u)
#define DR_MOTOR_SERVICE_SETUP_MAX_RETRIES      (3u)
#define DR_MOTOR_SERVICE_SETUP_START_DELAY_MS   (2000u)
#define DR_MOTOR_SERVICE_RX_DRAIN_MAX           (32u)
#define DR_MOTOR_SERVICE_ERROR_POLL_INTERVAL_MS (10u)
/* Existing return TX wait, shared by transport and its command owner. */
#define DR_CAN_TX_WAIT_MS                       (6000u)
/* Read-only startup parameter queries; no motion command retries. */
#define DR_PARAM_READ_WAIT_MS                   (1500u)
/* Isolate shared 0x1E before reads; not a motion or settling threshold. */
#define DR_PARAM_QUIET_MS                       (60u)

#endif
