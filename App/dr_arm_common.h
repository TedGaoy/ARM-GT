#ifndef DR_ARM_COMMON_H
#define DR_ARM_COMMON_H

#include <stdint.h>

#define DR_ARM_JOINT_COUNT (6u)

typedef struct
{
    float v[3];
} arm_vec3_t;

typedef struct
{
    float m[3][3];
} arm_mat3_t;

typedef enum
{
    DR_ARM_CTRL_DISABLED = 0,
    DR_ARM_CTRL_COMPLIANT,
    DR_ARM_CTRL_STANDBY_WAIT,
    DR_ARM_CTRL_STANDBY_RETURN,
    DR_ARM_CTRL_STANDBY_HOLD,
    DR_ARM_CTRL_STANDBY_ABORT,
    DR_ARM_CTRL_STANDBY_HOLD_WAIT,
    DR_ARM_CTRL_STANDBY_PAIR_WAIT,
    DR_ARM_CTRL_STANDBY_PAIR,
    DR_ARM_CTRL_GRAVITY_PRELOAD,
    DR_ARM_CTRL_GRAVITY_ACTIVE,
    DR_ARM_CTRL_GRAVITY_EXIT,
    DR_ARM_CTRL_GRAVITY_HOLD,
    DR_ARM_CTRL_GRAVITY_FAULT
} dr_arm_ctrl_mode_t;

#endif
