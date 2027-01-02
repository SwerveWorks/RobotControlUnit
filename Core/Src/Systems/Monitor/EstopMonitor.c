#include "../../../Inc/Systems/Monitor/EstopMonitor.h"
#include "../../../Inc/Utils/Common.h"

static int runEstopMonitor(void* self) {
    EstopMonitor* mon = (EstopMonitor*)self;
    if (!mon || !mon->estop_btn || !mon->chassis) {
        return _FAILURE;
    }

    int pressed = (getDigitalSensorReading(mon->estop_btn) == mon->active_level);
    if (pressed) {
        mon->tripped = 1;
        mon->chassis->faulted = 1;
        chassisDisarm(mon->chassis, "FAULT: E-Stop pressed");
        return _FAILURE;
    }

    mon->tripped = 0;
    return _SUCCESS;
}

void initEstopMonitor(EstopMonitor* monitor, const char* name, int hz,
                      ChassisController* chassis, DigitalSensor* estop_btn,
                      int active_level) {
    initMonitorSystem(&monitor->base, name, hz, m_ESTOP, VEHICLE_SHUTDOWN, runEstopMonitor);
    monitor->chassis = chassis;
    monitor->estop_btn = estop_btn;
    monitor->active_level = active_level ? 1 : 0;
    monitor->tripped = 0;
}
