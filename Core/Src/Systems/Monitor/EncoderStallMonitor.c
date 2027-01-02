#include "../../../Inc/Systems/Monitor/EncoderStallMonitor.h"
#include "../../../Inc/Utils/Common.h"

#include <math.h>
#include <stdlib.h>

static int runEncoderStallMonitor(void* self) {
    EncoderStallMonitor* mon = (EncoderStallMonitor*)self;
    if (!mon || !mon->module) {
        return _FAILURE;
    }

    SwerveModuleController* mod = mon->module;
    if (!mod->armed || mod->faulted) {
        mon->stall1_cycles = 0;
        mon->stall2_cycles = 0;
        mon->net1_counts = 0;
        mon->net2_counts = 0;
        return mod->faulted ? _FAILURE : _SUCCESS;
    }

    if (fabsf(mod->prev_d1) > mon->duty_threshold) {
        mon->stall1_cycles++;
        mon->net1_counts += mod->last_n1;
    } else {
        mon->stall1_cycles = 0;
        mon->net1_counts = 0;
    }

    if (fabsf(mod->prev_d2) > mon->duty_threshold) {
        mon->stall2_cycles++;
        mon->net2_counts += mod->last_n2;
    } else {
        mon->stall2_cycles = 0;
        mon->net2_counts = 0;
    }

    int bad1 = (mon->stall1_cycles >= mon->window_cycles) &&
               (labs(mon->net1_counts) < mon->min_net_counts);
    int bad2 = (mon->stall2_cycles >= mon->window_cycles) &&
               (labs(mon->net2_counts) < mon->min_net_counts);

    if (mon->stall1_cycles >= mon->window_cycles) {
        mon->stall1_cycles = 0;
        mon->net1_counts = 0;
    }
    if (mon->stall2_cycles >= mon->window_cycles) {
        mon->stall2_cycles = 0;
        mon->net2_counts = 0;
    }

    if (bad1 || bad2) {
        mon->tripped = 1;
        if (mon->telem_tripped) sendTelemetryValue(mon->telem_tripped, 1.0f);
        swerveLatchFault(mod, bad1
            ? "FAULT: ENC1 not counting (wiring/stall)"
            : "FAULT: ENC2 not counting (wiring/stall)");
        return _FAILURE;
    }

    if (mon->telem_tripped) sendTelemetryValue(mon->telem_tripped, 0.0f);
    return _SUCCESS;
}

void initEncoderStallMonitor(EncoderStallMonitor* monitor, const char* name, int hz,
                             SwerveModuleController* module) {
    initMonitorSystem(&monitor->base, name, hz, m_SWERVE_MODULE, SYSTEM_DISABLE, runEncoderStallMonitor);
    monitor->module = module;
    monitor->duty_threshold = 0.3f;
    monitor->window_cycles = 30;
    monitor->min_net_counts = 20;
    resetEncoderStallMonitor(monitor);
    monitor->telem_tripped = registerTelemetrySignal(name, TELEMETRY_STATUS, UNIT_BOOLEAN, 100, 0.0f, 1.0f);
}

void resetEncoderStallMonitor(EncoderStallMonitor* monitor) {
    if (!monitor) return;
    monitor->stall1_cycles = 0;
    monitor->stall2_cycles = 0;
    monitor->net1_counts = 0;
    monitor->net2_counts = 0;
    monitor->tripped = 0;
}
