#ifndef DR_SETUP_POLICY_H
#define DR_SETUP_POLICY_H

#include <stdint.h>

#define DR_SETUP_POLICY_IDLE            (0u)
#define DR_SETUP_POLICY_SET_INTERVAL    (1u)
#define DR_SETUP_POLICY_ENABLE_FEEDBACK (2u)
#define DR_SETUP_POLICY_VERIFY_WAIT     (3u)
#define DR_SETUP_POLICY_DONE            (4u)
#define DR_SETUP_POLICY_UNVERIFIED      (5u)

uint8_t DrSetupPolicy_InStartupDelay(uint32_t now, uint32_t start, uint32_t delay);
uint8_t DrSetupPolicy_StateFromPeriodic(uint8_t state, uint8_t periodic_valid);
uint8_t DrSetupPolicy_StateAfterVerify(uint8_t state, uint8_t retries, uint8_t max_retries,
                                       uint8_t timed_out,
                                       uint8_t *out_retries);
uint8_t DrSetupPolicy_ComputeMissingMask(const uint8_t *periodic_valid, uint8_t count);
uint8_t DrSetupPolicy_RoundSettled(const uint8_t *states, uint8_t count);

#endif
