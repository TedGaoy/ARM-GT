#ifndef DR_GRAVITY_TRIAL_CONFIG_H
#define DR_GRAVITY_TRIAL_CONFIG_H

/* First integrated gravity trial. Algorithm candidates, NOT calibrated motor
 * ratings or friction compensation. Native protocol already uses output Nm. */
#define DR_GC_HOLD_BEFORE_MS 2000u
#define DR_GC_UPDATE_MS 20u
#define DR_GC_MODEL_MAX_AGE_MS 100u
#define DR_GC_LIMITS_NM {0.4f, 2.5f, 1.5f, 0.4f, 0.4f, 0.25f}
/* User-approved local candidates from static1, 2026-11-16.
 * Multiply gravity ONLY, before damping. No bias or automatic parameter fitting.
 * J3/J5 have weak excitation: these are trial gains, not global calibration. */
#define DR_GC_GRAVITY_GAINS {1.0f, 0.53f, 0.72f, 4.4f, 4.0f, 1.0f}
/* Viscous damping Nm/(rad/s), expressed in model coordinates. */
#define DR_GC_DAMPING {0.08f, 0.15f, 0.10f, 0.05f, 0.05f, 0.10f}
#define DR_GC_RAMP_IN_MS 1500u
#define DR_GC_RAMP_OUT_MS 1000u
#define DR_GC_SLEW_NM_S {1.0f, 2.0f, 2.0f, 0.5f, 0.5f, 0.5f}
#define DR_GC_FILTER_HZ 5.0f

#endif
