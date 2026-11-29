#ifndef DR_STATIC_CALIBRATION_CONFIG_H
#define DR_STATIC_CALIBRATION_CONFIG_H

/* Diagnostic excursions in native output degrees, not calibrated corrections. */
#define DR_SC_POSE_COUNT 7u
#define DR_SC_APPROACH_DEG 8.0f /* Larger than twice the existing 3-degree tolerance. */
#define DR_SC_HOME_MS 1000u
#define DR_SC_SETTLE_MS 1000u
#define DR_SC_SAMPLE_MS 3000u

#endif
