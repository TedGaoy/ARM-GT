#ifndef DR_TELEMETRY_FORMAT_H
#define DR_TELEMETRY_FORMAT_H

#include "bsp_uart.h"
#include "dr_arm_diagnostics_snapshot.h"

#include <stddef.h>
#include <stdint.h>

size_t DrTelemetry_Format(const dr_arm_diagnostics_snapshot_t *snapshot,
                          const bsp_uart_stats_t *uart,
                          char *buffer,size_t capacity);
size_t DrTelemetry_FormatPose(const dr_arm_diagnostics_snapshot_t *snapshot,
                              char *buffer, size_t capacity);

#endif
