#ifndef DR_STATIC_CALIBRATION_H
#define DR_STATIC_CALIBRATION_H

#include <stdint.h>

typedef enum {
    DR_SC_HOME=0, DR_SC_LEAD, DR_SC_APPROACH, DR_SC_SETTLE,
    DR_SC_SAMPLE, DR_SC_RETURN, DR_SC_DONE, DR_SC_ABORT
} dr_static_cal_phase_t;

typedef struct {
    uint8_t phase, pose, completed;
    int8_t direction; /* +1 from smaller native angles; -1 from larger. */
    uint32_t window, done_window;
    float nominal_deg[3]; /* J2/J3/J5, native degrees. */
} dr_static_cal_status_t;

typedef struct {
    dr_static_cal_status_t status;
    float base_deg[6];
    uint32_t hold_ms;
    uint8_t configured, waiting_motion, saw_motion, timing;
} dr_static_calibration_t;

void DrStaticCalibration_Init(dr_static_calibration_t *ctx, const float base_deg[6]);
/* Pure sequencer. Return 1 exactly once per requested waypoint; no motor I/O.
 * holding means the executor confirmed position mode and completed CAN output.
 * Lost holding restarts settling/sampling; old partial windows stay distinguishable. */
uint8_t DrStaticCalibration_Update(dr_static_calibration_t *ctx, uint32_t now,
                                  uint8_t holding, uint8_t aborted, float target_deg[6]);

#endif
