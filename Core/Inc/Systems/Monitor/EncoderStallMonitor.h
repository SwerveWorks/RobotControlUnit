#ifndef SWERVEWORKS_ENCODERSTALLMONITOR_H
#define SWERVEWORKS_ENCODERSTALLMONITOR_H

#include <stdint.h>

#include "../MonitorSystem.h"
#include "../Controller/SwerveModule.h"
#include "../../Utils/Telemetry.h"

// Monitors a single SwerveModuleController for dead/unplugged encoders or
// stalled motors (high duty for N cycles with fewer than min_net_counts).
typedef struct {
    MonitorSystem base;
    SwerveModuleController* module;

    float duty_threshold;   // Default 0.3f
    int window_cycles;      // Default 30 (300 ms at 100 Hz)
    int32_t min_net_counts; // Default 20 counts over the window

    int stall1_cycles;
    int stall2_cycles;
    int32_t net1_counts;
    int32_t net2_counts;
    int tripped;
    TelemetrySignal* telem_tripped;
} EncoderStallMonitor;

/**
 * @brief Initializes the encoder stall/disconnect monitor for a swerve module.
 *
 * @param monitor Pointer to the EncoderStallMonitor structure to initialize.
 * @param name    Name of the monitor system.
 * @param hz      Update frequency in Hertz.
 * @param module  Pointer to the SwerveModuleController to supervise.
 */
void initEncoderStallMonitor(EncoderStallMonitor* monitor, const char* name, int hz,
                             SwerveModuleController* module);

/**
 * @brief Resets stall counters and clears the tripped flag (e.g. on re-arm).
 *
 * @param monitor Pointer to the EncoderStallMonitor structure to reset.
 */
void resetEncoderStallMonitor(EncoderStallMonitor* monitor);

#endif // SWERVEWORKS_ENCODERSTALLMONITOR_H
