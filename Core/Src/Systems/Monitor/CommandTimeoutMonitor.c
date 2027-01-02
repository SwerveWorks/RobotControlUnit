#include "../../../Inc/Systems/Monitor/CommandTimeoutMonitor.h"
#include "../../../Inc/Utils/Common.h"

static int runCommandTimeoutMonitor(void* self) {
    CommandTimeoutMonitor* mon = (CommandTimeoutMonitor*)self;
    if (!mon || !mon->chassis) {
        return _FAILURE;
    }

    ChassisController* ch = mon->chassis;
    if (!ch->armed || mon->timeout_ms == 0u) {
        mon->tripped = 0;
        return _SUCCESS;
    }

    uint32_t elapsed = ch->now_ms - ch->last_cmd_ms;
    if (elapsed > mon->timeout_ms) {
        mon->tripped = 1;
        ch->faulted = 1;
        chassisDisarm(ch, "FAULT: Command timeout");
        return _FAILURE;
    }

    mon->tripped = 0;
    return _SUCCESS;
}

void initCommandTimeoutMonitor(CommandTimeoutMonitor* monitor, const char* name, int hz,
                               ChassisController* chassis, uint32_t timeout_ms) {
    initMonitorSystem(&monitor->base, name, hz, m_COMMS, SYSTEM_DISABLE, runCommandTimeoutMonitor);
    monitor->chassis = chassis;
    monitor->timeout_ms = timeout_ms;
    monitor->tripped = 0;
}
