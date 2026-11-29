#include "dr_setup_policy.h"

#include <stddef.h>

uint8_t DrSetupPolicy_InStartupDelay(uint32_t now, uint32_t start, uint32_t delay)
{
    return ((uint32_t)(now - start) < delay) ? 1u : 0u;
}

uint8_t DrSetupPolicy_StateFromPeriodic(uint8_t state, uint8_t valid)
{
    return (valid != 0u) ? DR_SETUP_POLICY_DONE : state;
}

uint8_t DrSetupPolicy_StateAfterVerify(uint8_t state, uint8_t retries, uint8_t max_retries,
                                       uint8_t timed_out,
                                       uint8_t *out_retries)
{
    if (out_retries == NULL) return state;
    *out_retries = retries;
    if (timed_out != 0u)
    {
        if (retries < max_retries)
        {
            *out_retries = (uint8_t)(retries + 1u);
            return DR_SETUP_POLICY_ENABLE_FEEDBACK;
        }
        return DR_SETUP_POLICY_UNVERIFIED;
    }
    return state;
}

uint8_t DrSetupPolicy_ComputeMissingMask(const uint8_t *valid, uint8_t count)
{
    uint8_t mask = 0u;
    uint8_t i;
    if ((valid == NULL) || (count > 8u)) return 0u;
    for (i = 0u; i < count; ++i) if (valid[i] == 0u) mask |= (uint8_t)(1u << i);
    return mask;
}

uint8_t DrSetupPolicy_RoundSettled(const uint8_t *states, uint8_t count)
{
    uint8_t i;
    if ((states == NULL) || (count > 8u)) return 0u;
    for (i = 0u; i < count; ++i)
        if ((states[i] != DR_SETUP_POLICY_DONE) &&
            (states[i] != DR_SETUP_POLICY_UNVERIFIED)) return 0u;
    return 1u;
}
