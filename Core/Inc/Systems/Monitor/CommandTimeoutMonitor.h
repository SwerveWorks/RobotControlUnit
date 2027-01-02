#ifndef SWERVEWORKS_COMMANDTIMEOUTMONITOR_H
#define SWERVEWORKS_COMMANDTIMEOUTMONITOR_H

#include <stdint.h>

#include "../MonitorSystem.h"
#include "../Controller/ChassisController.h"
#include "../../Utils/Telemetry.h"

// Monitors command freshness on ChassisController.
// If timeout_ms > 0 and no command arrives within timeout_ms while armed,
// disarms the chassis so targets do not persist if the link drops.
// Set timeout_ms = 0 to disable timeout during tethered bench testing.
typedef struct {
    MonitorSystem base;
    ChassisController* chassis;
    uint32_t timeout_ms;
    int tripped;
    TelemetrySignal* telem_tripped;
} CommandTimeoutMonitor;

/**
 * @brief Initializes the command timeout monitor for a chassis controller.
 *
 * @param monitor    Pointer to the CommandTimeoutMonitor structure to initialize.
 * @param name       Name of the monitor system.
 * @param hz         Update frequency in Hertz.
 * @param chassis    Pointer to the ChassisController to supervise.
 * @param timeout_ms Maximum allowed command age in milliseconds (0 disables).
 */
void initCommandTimeoutMonitor(CommandTimeoutMonitor* monitor, const char* name, int hz,
                               ChassisController* chassis, uint32_t timeout_ms);

#endif // SWERVEWORKS_COMMANDTIMEOUTMONITOR_H
