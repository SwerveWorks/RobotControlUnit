#include "../../../Inc/Systems/Controller/ChassisController.h"
#include "../../../Inc/Utils/Common.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef TEST_MODE
#include "stm32f7xx_hal.h"
#endif

#define CHASSIS_PI_F 3.14159265f

static float wrapAngle(float a) {
    while (a >  CHASSIS_PI_F) a -= 2.0f * CHASSIS_PI_F;
    while (a < -CHASSIS_PI_F) a += 2.0f * CHASSIS_PI_F;
    return a;
}

ChassisConfig chassisDefaultConfig(void) {
    ChassisConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.num_modules     = NUM_SWERVE_MODULES;
    cfg.mod_x[0]        =  0.0f;
    cfg.mod_y[0]        =  0.15f; // Module 1 (left)
    cfg.mod_x[1]        =  0.0f;
    cfg.mod_y[1]        = -0.15f; // Module 2 (right)
    cfg.wheel_radius_m  = 0.0254f; // 2 in wheel diameter (1 in radius)
    cfg.max_wheel_rad_s = 36.0f;
    return cfg;
}

static void publishChassisTelemetry(const ChassisController* ch) {
    if (ch->telem_armed)     sendTelemetryValue(ch->telem_armed,     (float)ch->armed);
    if (ch->telem_mode)      sendTelemetryValue(ch->telem_mode,      (float)ch->mode);
    if (ch->telem_faulted)   sendTelemetryValue(ch->telem_faulted,   (float)ch->faulted);
    if (ch->telem_vx_ref)    sendTelemetryValue(ch->telem_vx_ref,    ch->vx_ref);
    if (ch->telem_vy_ref)    sendTelemetryValue(ch->telem_vy_ref,    ch->vy_ref);
    if (ch->telem_omega_ref) sendTelemetryValue(ch->telem_omega_ref, ch->omega_ref);
}

static int updateChassis(ControllerSystem* controller) {
    if (!controller || !controller->child) {
        return _FAILURE;
    }
    ChassisController* ch = (ChassisController*)controller->child;

#ifndef TEST_MODE
    ch->now_ms = HAL_GetTick();
#endif

    int n = ch->cfg.num_modules;
    if (!ch->armed || ch->faulted) {
        for (int i = 0; i < n; i++) {
            ch->out_spd_ref[i] = 0.0f;
        }
        publishChassisTelemetry(ch);
        return _SUCCESS;
    }

    if (ch->mode == CHASSIS_MODE_DIRECT) {
        for (int i = 0; i < n; i++) {
            ch->out_ang_ref[i] = ch->direct_ang_ref[i];
            ch->out_spd_ref[i] = ch->direct_spd_ref[i];
        }
        publishChassisTelemetry(ch);
        return _SUCCESS;
    }

    // CHASSIS_MODE_TWIST: N-module differential swerve inverse kinematics
    float ang_cmd[MAX_SWERVE_MODULES];
    float spd_cmd[MAX_SWERVE_MODULES];
    float max_spd = 0.0f;
    float inv_r = (ch->cfg.wheel_radius_m > 1e-5f) ? (1.0f / ch->cfg.wheel_radius_m) : 0.0f;

    for (int i = 0; i < n; i++) {
        float vx_i = ch->vx_ref - ch->omega_ref * ch->cfg.mod_y[i];
        float vy_i = ch->vy_ref + ch->omega_ref * ch->cfg.mod_x[i];
        float v_i  = sqrtf(vx_i * vx_i + vy_i * vy_i);

        spd_cmd[i] = v_i * inv_r;
        if (v_i > 1e-4f) {
            ang_cmd[i] = atan2f(vy_i, vx_i);
        } else {
            // Hold previous heading when commanded linear speed is zero
            ang_cmd[i] = ch->out_ang_ref[i];
        }

        if (spd_cmd[i] > max_spd) {
            max_spd = spd_cmd[i];
        }
    }

    // Proportionally desaturate wheel speeds if any module exceeds max_wheel_rad_s
    if (max_spd > ch->cfg.max_wheel_rad_s && max_spd > 1e-5f) {
        float scale = ch->cfg.max_wheel_rad_s / max_spd;
        for (int i = 0; i < n; i++) {
            spd_cmd[i] *= scale;
        }
    }

    for (int i = 0; i < n; i++) {
        ch->out_ang_ref[i] = ang_cmd[i];
        ch->out_spd_ref[i] = spd_cmd[i];
    }
    publishChassisTelemetry(ch);
    return _SUCCESS;
}

void initChassisController(ChassisController* chassis, const char* name, int hz,
                           const ChassisConfig* cfg) {
    memset(chassis, 0, sizeof(*chassis));
    chassis->cfg = cfg ? *cfg : chassisDefaultConfig();
    if (chassis->cfg.num_modules < 1) {
        chassis->cfg.num_modules = 1;
    } else if (chassis->cfg.num_modules > MAX_SWERVE_MODULES) {
        chassis->cfg.num_modules = MAX_SWERVE_MODULES;
    }
    chassis->mode = CHASSIS_MODE_DIRECT;

    initControllerSystem(&chassis->base, name, hz, c_CHASSIS, updateChassis, chassis);
    chassis->base.state = c_idle;

    char sig_name[32];
    snprintf(sig_name, sizeof(sig_name), "%s_armed", name);
    chassis->telem_armed = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_BOOLEAN, 100, 0.0f, 1.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_mode", name);
    chassis->telem_mode = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_ENUM, 100, 0.0f, 1.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_faulted", name);
    chassis->telem_faulted = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_BOOLEAN, 100, 0.0f, 1.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_vx_ref", name);
    chassis->telem_vx_ref = registerTelemetrySignal(sig_name, TELEMETRY_DEBUG, UNIT_MS, 100, -5.0f, 5.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_vy_ref", name);
    chassis->telem_vy_ref = registerTelemetrySignal(sig_name, TELEMETRY_DEBUG, UNIT_MS, 100, -5.0f, 5.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_omega_ref", name);
    chassis->telem_omega_ref = registerTelemetrySignal(sig_name, TELEMETRY_DEBUG, UNIT_RAD_PER_SEC, 100, -20.0f, 20.0f);
}

int chassisSetMode(ChassisController* chassis, ChassisControlMode mode) {
    if (!chassis || (mode != CHASSIS_MODE_DIRECT && mode != CHASSIS_MODE_TWIST)) {
        return _FAILURE;
    }
    if (chassis->mode != mode) {
        chassis->mode = mode;
        chassis->vx_ref = 0.0f;
        chassis->vy_ref = 0.0f;
        chassis->omega_ref = 0.0f;
        for (int i = 0; i < chassis->cfg.num_modules; i++) {
            chassis->direct_spd_ref[i] = 0.0f;
            chassis->out_spd_ref[i] = 0.0f;
        }
    }
    return _SUCCESS;
}

void chassisArm(ChassisController* chassis, uint32_t now_ms) {
    if (!chassis) return;
    chassis->armed = 1;
    chassis->faulted = 0;
    chassis->fault_msg[0] = '\0';
    chassis->now_ms = now_ms;
    chassis->last_cmd_ms = now_ms;
    chassis->vx_ref = 0.0f;
    chassis->vy_ref = 0.0f;
    chassis->omega_ref = 0.0f;
    for (int i = 0; i < chassis->cfg.num_modules; i++) {
        chassis->direct_spd_ref[i] = 0.0f;
        chassis->out_spd_ref[i] = 0.0f;
    }
}

void chassisDisarm(ChassisController* chassis, const char* reason) {
    if (!chassis) return;
    chassis->armed = 0;
    chassis->vx_ref = 0.0f;
    chassis->vy_ref = 0.0f;
    chassis->omega_ref = 0.0f;
    for (int i = 0; i < chassis->cfg.num_modules; i++) {
        chassis->direct_spd_ref[i] = 0.0f;
        chassis->out_spd_ref[i] = 0.0f;
    }
    if (reason) {
        snprintf(chassis->fault_msg, sizeof(chassis->fault_msg), "%s", reason);
    }
}

int chassisSetCommand(ChassisController* chassis, const ChassisCommand* cmd, uint32_t now_ms) {
    if (!chassis || !cmd) {
        return _FAILURE;
    }
    if (cmd->mode != chassis->mode) {
        return _FAILURE;
    }

    if (cmd->mode == CHASSIS_MODE_TWIST) {
        chassis->vx_ref    = cmd->data.twist.vx;
        chassis->vy_ref    = cmd->data.twist.vy;
        chassis->omega_ref = cmd->data.twist.omega;
    } else {
        int idx = cmd->data.direct.module_idx;
        if (idx < 0 || idx >= chassis->cfg.num_modules) {
            return _FAILURE;
        }
        chassis->direct_ang_ref[idx] = wrapAngle(cmd->data.direct.ang_ref);
        chassis->direct_spd_ref[idx] = cmd->data.direct.spd_ref;
    }

    chassis->last_cmd_ms = now_ms;
    return _SUCCESS;
}

void chassisSetTimestamp(ChassisController* chassis, uint32_t now_ms) {
    if (!chassis) return;
    chassis->now_ms = now_ms;
}

int chassisGetModuleTarget(const ChassisController* chassis, int module_idx,
                           float* ang_out, float* spd_out) {
    if (!chassis || !ang_out || !spd_out) {
        return _FAILURE;
    }
    if (module_idx < 0 || module_idx >= chassis->cfg.num_modules) {
        return _FAILURE;
    }
    if (chassis->base.state != c_validated || !chassis->armed || chassis->faulted) {
        return _FAILURE;
    }

    *ang_out = chassis->out_ang_ref[module_idx];
    *spd_out = chassis->out_spd_ref[module_idx];
    return _SUCCESS;
}
