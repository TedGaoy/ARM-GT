#ifndef DR_STANDBY_LIMITS_H
#define DR_STANDBY_LIMITS_H

/* Prior DR encoder operating-range screen, not a mechanical joint limit. */
#define DR_STANDBY_ENCODER_LIMIT_DEG 8000.0f
/* User-approved J1/J2 driver range, centered on recorded standby targets.
 * Applied/read back every firmware start; motor zero and flash are unchanged. */
#define DR_STANDBY_J12_HALF_RANGE_DEG 180.0f
#define DR_STANDBY_RANGE_READBACK_TOLERANCE_DEG 0.001f
/* Legacy bounded-position primitive. Streaming uses a continuous trajectory,
 * not these 6-degree/1-degree per-segment gates. */
#define DR_STANDBY_SEGMENT_MAX_DEG 6.0f
#define DR_STANDBY_SPEED_MAX_RPM (25.0f / 6.0f)
#define DR_STANDBY_ACCEL_RPM_S 2.5f
/* User-approved startup, settling and timeout parameters. */
#define DR_STANDBY_START_DELAY_MS 3000u
#define DR_STANDBY_PAIR_PAUSE_MS 400u
#define DR_STANDBY_PAIR_MASK 0x06u
#define DR_STANDBY_REST_MASK 0x39u /* J1/J4/J5/J6 share one trajectory. */
/* Temporary direction observation: chosen diagnostic excursion, not calibration. */
#define DR_DIRECTION_STEP_DEG 10.0f
#define DR_DIRECTION_HOLD_MS 2000u
/* Streaming interpolation update; existing 2.5 rpm/s means 15 deg/s². */
#define DR_STANDBY_POINT_PERIOD_MS 10u
#define DR_STANDBY_TARGET_TOLERANCE_DEG 3.0f
/* 0: never abort return solely for finite speed feedback; 1: enable the
 * threshold below. User requested OFF after the 32.76 deg/s trial event. */
#ifndef DR_STANDBY_SPEED_ABORT_ENABLED
#define DR_STANDBY_SPEED_ABORT_ENABLED 0u
#endif
/* User-authorized feedback margin; does not raise generated commands.
 * Speed: 25 deg/s * 1.30 = 32.5 deg/s; measured acceleration has no abort gate. */
#define DR_STANDBY_FEEDBACK_MARGIN 1.30f
#define DR_STANDBY_SPEED_ABORT_RPM (DR_STANDBY_SPEED_MAX_RPM * DR_STANDBY_FEEDBACK_MARGIN)
#define DR_STANDBY_AXIS_TIMEOUT_MS 360000u
#define DR_STANDBY_SEGMENT_TIMEOUT_MS 6000u /* TX completion / final arrival wait */
#define DR_STANDBY_SETTLE_MS 100u /* Final position confirmation only; no speed gate. */
#define DR_STANDBY_SEGMENT_TOLERANCE_DEG 1.0f
#define DR_STANDBY_STOP_INTERVAL_MS 50u
#define DR_STANDBY_STOP_ATTEMPTS_MAX 3u

#endif
