#ifndef DR_TEACH_STREAM_H
#define DR_TEACH_STREAM_H
#include <stdint.h>
#define DR_TEACH_FRAME_SIZE 38u
#define DR_TEACH_QUEUE 12u
enum { DR_TEACH_IDLE, DR_TEACH_ARMING, DR_TEACH_READY, DR_TEACH_RUN,
       DR_TEACH_HOLD, DR_TEACH_ERROR, DR_TEACH_AT_START };
typedef struct { uint32_t ms; int32_t mdeg[6]; uint8_t last; } dr_teach_point_t;
typedef struct {
    uint32_t ms;
    uint16_t session, accepted;
    uint16_t crc_errors, sequence_gaps;
    uint8_t state, free, error;
} dr_teach_status_t;
typedef struct {
    dr_teach_status_t status;
    dr_teach_point_t queue[DR_TEACH_QUEUE], current;
    uint8_t bytes[DR_TEACH_FRAME_SIZE], used, head, count, resume, stop;
    uint16_t next;
    uint32_t last_time, tick, empty_since;
} dr_teach_stream_t;
void DrTeach_Init(dr_teach_stream_t *s);
/* Returns an opcode only for a valid CRC-framed command; no hardware access. */
uint8_t DrTeach_Byte(dr_teach_stream_t *s, uint8_t byte);
/* Control owner supplies readiness; 1 when a new position must be submitted. */
uint8_t DrTeach_Step(dr_teach_stream_t *s, uint32_t now, uint8_t ready, float q[6]);
void DrTeach_AcceptStep(dr_teach_stream_t *s, uint32_t now);
void DrTeach_Abort(dr_teach_stream_t *s, uint8_t error);
void DrTeach_ReleaseStart(dr_teach_stream_t *s, uint32_t now);
#endif
