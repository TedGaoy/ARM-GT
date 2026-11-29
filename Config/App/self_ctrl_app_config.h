#ifndef SELF_CTRL_APP_CONFIG_H
#define SELF_CTRL_APP_CONFIG_H

/* Write 31002=2 ms and 22001=1; verify by observing periodic feedback. */
#define SELF_CTRL_ENABLE_FEEDBACK_SETUP (1u)

/* Control profile permits the automatic position return and hold only. */
#ifndef SELF_CTRL_STANDBY_RETURN
#define SELF_CTRL_STANDBY_RETURN 0
#endif

#ifndef SELF_CTRL_POSE_CAPTURE
#define SELF_CTRL_POSE_CAPTURE 0
#endif
#ifndef SELF_CTRL_DIRECTION_PROBE
#define SELF_CTRL_DIRECTION_PROBE 0
#endif
#ifndef SELF_CTRL_MODEL_OBSERVER
#define SELF_CTRL_MODEL_OBSERVER 0
#endif
#ifndef SELF_CTRL_GRAVITY_OUTPUT
#define SELF_CTRL_GRAVITY_OUTPUT 0
#endif
#ifndef SELF_CTRL_STATIC_CALIBRATION
#define SELF_CTRL_STATIC_CALIBRATION 0
#endif
#if SELF_CTRL_STATIC_CALIBRATION != 0 && (SELF_CTRL_STANDBY_RETURN == 0 || SELF_CTRL_MODEL_OBSERVER == 0 || SELF_CTRL_GRAVITY_OUTPUT != 0 || SELF_CTRL_DIRECTION_PROBE != 0 || SELF_CTRL_POSE_CAPTURE != 0)
#error "Static calibration requires exclusive position hold and compute-only model"
#endif
#define SELF_CTRL_FAST_POSE (SELF_CTRL_GRAVITY_OUTPUT != 0 || SELF_CTRL_STATIC_CALIBRATION != 0)
#if SELF_CTRL_GRAVITY_OUTPUT != 0 && (SELF_CTRL_STANDBY_RETURN == 0 || SELF_CTRL_MODEL_OBSERVER == 0 || SELF_CTRL_POSE_CAPTURE != 0 || SELF_CTRL_DIRECTION_PROBE != 0)
#error "Gravity output requires exclusive standby/model commissioning profile"
#endif
#if SELF_CTRL_MODEL_OBSERVER != 0 && SELF_CTRL_DIRECTION_PROBE != 0
#error "Model observation and one-shot direction motion are separate profiles"
#endif
#if SELF_CTRL_DIRECTION_PROBE != 0 && SELF_CTRL_STANDBY_RETURN == 0
#error "Direction observation requires the position-return executor"
#endif
#if SELF_CTRL_POSE_CAPTURE != 0 && SELF_CTRL_STANDBY_RETURN != 0
#error "Pose capture must never enable automatic motion"
#endif

#if SELF_CTRL_FAST_POSE
/* Fast angles are independent of the lower-rate verbose diagnostic packets. */
#define SELF_CTRL_TELEMETRY_PERIOD_MS   (200u)
#define SELF_CTRL_POSE_STREAM_PERIOD_MS (20u)
#else
#define SELF_CTRL_TELEMETRY_PERIOD_MS   (100u)
#endif
#define SELF_CTRL_TELEMETRY_MAX_BYTES   (768u)
#define SELF_CTRL_TELEMETRY_PROTOCOL_VERSION (2u)

#if SELF_CTRL_TELEMETRY_MAX_BYTES > 768u
#error "Telemetry packet budget must not exceed 768 bytes"
#endif

#endif
