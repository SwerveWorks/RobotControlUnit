#ifndef SWERVEWORKS_ESTOPMONITOR_H
#define SWERVEWORKS_ESTOPMONITOR_H

#include "../MonitorSystem.h"
#include "../Controller/ChassisController.h"
#include "../../Sensors/DigitalSensor.h"
#include "../../Utils/Telemetry.h"

// Monitors the hardware E-Stop / USER button (PC13 on NUCLEO-F767ZI).
// When active, immediately disarms the chassis and all swerve modules.
typedef struct {
    MonitorSystem base;
    ChassisController* chassis;
    DigitalSensor* estop_btn;
    int active_level; // 1 for active-high (Nucleo USER_Btn), 0 for active-low
    int tripped;
    TelemetrySignal* telem_tripped;
} EstopMonitor;

/**
 * @brief Initializes the E-Stop monitor and binds it to a chassis and button sensor.
 *
 * @param monitor      Pointer to the EstopMonitor structure to initialize.
 * @param name         Name of the monitor system.
 * @param hz           Update frequency in Hertz.
 * @param chassis      Pointer to the ChassisController to disarm on E-Stop.
 * @param estop_btn    Pointer to the DigitalSensor reading the E-Stop input.
 * @param active_level Logic level that indicates E-Stop is pressed (1 or 0).
 */
void initEstopMonitor(EstopMonitor* monitor, const char* name, int hz,
                      ChassisController* chassis, DigitalSensor* estop_btn,
                      int active_level);

#endif // SWERVEWORKS_ESTOPMONITOR_H
