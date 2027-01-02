/*
 * SwerveModule.c - Downstream differential swerve module LQR controller.
 *
 * Execution flow per 100 Hz UPDATE(&mod.base.system.updateable):
 *   1. updateSwerveModule()       [ControllerSystem.updateController]
 *        a. readEncodersAndKinematics() : sample enc1/enc2 -> angle, rate, speed
 *        b. pullChassisTarget()         : pull validated target & arm state from ChassisController
 *        c. computeLqr()                : compute (d1, d2) via discrete LQR (or open-loop test)
 *   2. c_defaultSafety()          [ControllerSystem.safety]
 *        - runs EncoderStallMonitor -> calls swerveLatchFault() on stall/dead encoder
 *   3. writeSwerveModuleOutputs() [ControllerSystem.writeOutputs, ONLY called when c_validated]
 *        - writes (m1_sign*d1, m2_sign*d2) to TIM1 PWM if armed, else 1500 us neutral
 */

#include "../../../Inc/Systems/Controller/SwerveModule.h"
#include "../../../Inc/Utils/Common.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static void resetLqrState(SwerveModuleController* mod) {
    mod->us_prev = 0.0f;
    mod->ud_prev = 0.0f;
    mod->integ = 0.0f;
}

float swerveWrapAngle(float a) {
    while (a >  SWERVE_PI_F) a -= 2.0f * SWERVE_PI_F;
    while (a < -SWERVE_PI_F) a += 2.0f * SWERVE_PI_F;
    return a;
}

SwerveModuleConfig swerveModuleDefaultConfig(void) {
    SwerveModuleConfig cfg = {
        .m1_sign        =  1.0f,
        .m2_sign        = -1.0f,
        .e1_sign        =  1.0f,
        .e2_sign        = -1.0f,
        .counts_per_rev = 292.1f,
        .steer_ratio    = 5.8333f,
        .wheel_ratio    = 1.1667f,
        .dt             = 0.01f,
        .drive_max      = 36.0f,
        .deadband       = 0.00873f,
        .test_duty      = 0.4f,
        .Ks             = { 5.6033f, 0.2181f, 0.3163f },
        .Kd             = { 0.0537f, 0.2437f, 0.2863f },
    };
    return cfg;
}

// Step 1a: Sample quadrature encoders and update differential kinematics
static void readEncodersAndKinematics(SwerveModuleController* mod) {
    const SwerveModuleConfig* c = &mod->cfg;

    int16_t n1 = mod->enc1 ? getQuadEncoderReading(mod->enc1) : 0;
    int16_t n2 = mod->enc2 ? getQuadEncoderReading(mod->enc2) : 0;
    mod->last_n1 = n1;
    mod->last_n2 = n2;

    float rad_per_count = (2.0f * SWERVE_PI_F) / c->counts_per_rev;
    float q1 = c->e1_sign * (float)n1 * rad_per_count;
    float q2 = c->e2_sign * (float)n2 * rad_per_count;
    mod->m1_rad += q1;
    mod->m2_rad += q2;

    mod->angle = (mod->m1_rad + mod->m2_rad) / (2.0f * c->steer_ratio);
    mod->rate += 0.5f * ((q1 + q2) / (2.0f * c->steer_ratio * c->dt) - mod->rate);
    mod->speed += 0.5f * ((q1 - q2) / (2.0f * c->wheel_ratio * c->dt) - mod->speed);
}

// Step 1b: Pull validated (ang_ref, spd_ref) and arm state from upstream ChassisController
static void pullChassisTarget(SwerveModuleController* mod) {
    if (!mod->chassis || mod->test_mode != SWERVE_TEST_NONE) {
        return;
    }

    float target_ang = 0.0f;
    float target_spd = 0.0f;
    if (chassisGetModuleTarget(mod->chassis, mod->module_idx, &target_ang, &target_spd) == _SUCCESS) {
        if (!mod->armed && !mod->faulted) {
            mod->armed = 1;
            resetLqrState(mod);
        }
        mod->ang_ref = swerveWrapAngle(target_ang);
        mod->spd_ref = clampf(target_spd, -mod->cfg.drive_max, mod->cfg.drive_max);
    } else if (mod->armed) {
        mod->armed = 0;
        resetLqrState(mod);
    }
}

// Step 1c: Discrete LQR matching swerve_lqr.py (steering priority + >90 deg reversal + anti-windup)
static void computeLqr(SwerveModuleController* mod, float* out_d1, float* out_d2) {
    const SwerveModuleConfig* c = &mod->cfg;

    float err = swerveWrapAngle(mod->angle - mod->ang_ref);
    float spd_ref = mod->spd_ref;
    if (fabsf(err) > SWERVE_PI_F * 0.5f) {
        err = swerveWrapAngle(err + SWERVE_PI_F);
        spd_ref = -spd_ref;
    }
    spd_ref = clampf(spd_ref, -c->drive_max, c->drive_max);

    float us = -(c->Ks[0] * err + c->Ks[1] * mod->rate + c->Ks[2] * mod->us_prev);
    if (fabsf(err) < c->deadband && fabsf(mod->rate) < 0.3f) {
        us = 0.0f;
    }
    us = clampf(us, -1.0f, 1.0f);

    float e = mod->speed - spd_ref;
    float ff = spd_ref / c->drive_max;
    float ud = ff - (c->Kd[0] * e + c->Kd[1] * (mod->ud_prev - ff) + c->Kd[2] * mod->integ);

    float lim = 1.0f - fabsf(us); // Steering has priority
    float sat = clampf(ud, -lim, lim);
    if (ud == sat || e * ud > 0.0f) { // Conditional integration anti-windup
        mod->integ += e * c->dt;
    }

    mod->us_prev = us;
    mod->ud_prev = sat;
    *out_d1 = us + sat;
    *out_d2 = us - sat;
}

static void publishModuleTelemetry(const SwerveModuleController* mod) {
    if (mod->telem_ang)     sendTelemetryValue(mod->telem_ang,     swerveWrapAngle(mod->angle));
    if (mod->telem_ang_ref) sendTelemetryValue(mod->telem_ang_ref, mod->ang_ref);
    if (mod->telem_rate)    sendTelemetryValue(mod->telem_rate,    mod->rate);
    if (mod->telem_spd)     sendTelemetryValue(mod->telem_spd,     mod->speed);
    if (mod->telem_spd_ref) sendTelemetryValue(mod->telem_spd_ref, mod->spd_ref);
    if (mod->telem_armed)   sendTelemetryValue(mod->telem_armed,   (float)mod->armed);
    if (mod->telem_faulted) sendTelemetryValue(mod->telem_faulted, (float)mod->faulted);
}

// Phase 1 (ControllerSystem.updateController): read sensors, pull target, compute duties
static int updateSwerveModule(ControllerSystem* controller) {
    if (!controller || !controller->child) {
        return _FAILURE;
    }
    SwerveModuleController* mod = (SwerveModuleController*)controller->child;

    readEncodersAndKinematics(mod);
    pullChassisTarget(mod);

    // Preserve previous cycle's duties for EncoderStallMonitor
    mod->prev_d1 = mod->d1;
    mod->prev_d2 = mod->d2;

    float d1 = 0.0f;
    float d2 = 0.0f;
    if (mod->armed && !mod->faulted) {
        if (mod->test_mode != SWERVE_TEST_NONE) {
            d1 = mod->cfg.test_duty;
            d2 = (mod->test_mode == SWERVE_TEST_PIVOT) ? mod->cfg.test_duty : -mod->cfg.test_duty;
            if (++mod->test_ticks > 100) {
                mod->armed = 0;
                mod->test_mode = SWERVE_TEST_NONE;
                mod->test_ticks = 0;
                d1 = 0.0f;
                d2 = 0.0f;
            }
        } else {
            computeLqr(mod, &d1, &d2);
        }
    }

    mod->d1 = d1;
    mod->d2 = d2;
    publishModuleTelemetry(mod);
    return _SUCCESS;
}

// Phase 3 (ControllerSystem.writeOutputs): ONLY called after all safety monitors pass
static int writeSwerveModuleOutputs(ControllerSystem* controller) {
    if (!controller || !controller->child) {
        return _FAILURE;
    }
    SwerveModuleController* mod = (SwerveModuleController*)controller->child;

    if (mod->armed && !mod->faulted) {
        if (mod->motor1) writePwmOutputData(mod->motor1, mod->cfg.m1_sign * mod->d1);
        if (mod->motor2) writePwmOutputData(mod->motor2, mod->cfg.m2_sign * mod->d2);
    } else {
        mod->d1 = 0.0f;
        mod->d2 = 0.0f;
        if (mod->motor1) writePwmOutputNeutral(mod->motor1);
        if (mod->motor2) writePwmOutputNeutral(mod->motor2);
    }
    return _SUCCESS;
}

void initSwerveModule(SwerveModuleController* mod, const char* name,
                      const SwerveModuleConfig* cfg,
                      const ChassisController* chassis, int module_idx,
                      QuadEncoderSensor* enc1, QuadEncoderSensor* enc2,
                      PwmOutput* motor1, PwmOutput* motor2,
                      DigitalSensor* hall_sensor) {
    memset(mod, 0, sizeof(*mod));
    mod->cfg = cfg ? *cfg : swerveModuleDefaultConfig();
    mod->chassis = chassis;
    mod->module_idx = module_idx;
    mod->enc1 = enc1;
    mod->enc2 = enc2;
    mod->motor1 = motor1;
    mod->motor2 = motor2;
    mod->hall_sensor = hall_sensor;

    int hz = (mod->cfg.dt > 0.0f) ? (int)(1.0f / mod->cfg.dt + 0.5f) : 100;
    initControllerSystem(&mod->base, name, hz, c_SWERVE_MODULE, updateSwerveModule, mod);
    mod->base.writeOutputs = writeSwerveModuleOutputs;
    mod->base.state = c_idle;

    if (mod->motor1) writePwmOutputNeutral(mod->motor1);
    if (mod->motor2) writePwmOutputNeutral(mod->motor2);

    char sig_name[32];
    snprintf(sig_name, sizeof(sig_name), "%s_ang", name);
    mod->telem_ang = registerTelemetrySignal(sig_name, TELEMETRY_SENSOR, UNIT_RADIANS, 100, -SWERVE_PI_F, SWERVE_PI_F);
    snprintf(sig_name, sizeof(sig_name), "%s_ang_ref", name);
    mod->telem_ang_ref = registerTelemetrySignal(sig_name, TELEMETRY_DEBUG, UNIT_RADIANS, 100, -SWERVE_PI_F, SWERVE_PI_F);
    snprintf(sig_name, sizeof(sig_name), "%s_rate", name);
    mod->telem_rate = registerTelemetrySignal(sig_name, TELEMETRY_SENSOR, UNIT_RAD_PER_SEC, 100, -20.0f, 20.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_spd", name);
    mod->telem_spd = registerTelemetrySignal(sig_name, TELEMETRY_SENSOR, UNIT_RAD_PER_SEC, 100, -40.0f, 40.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_spd_ref", name);
    mod->telem_spd_ref = registerTelemetrySignal(sig_name, TELEMETRY_DEBUG, UNIT_RAD_PER_SEC, 100, -40.0f, 40.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_armed", name);
    mod->telem_armed = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_BOOLEAN, 100, 0.0f, 1.0f);
    snprintf(sig_name, sizeof(sig_name), "%s_faulted", name);
    mod->telem_faulted = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_BOOLEAN, 100, 0.0f, 1.0f);
}

void swerveStartOpenLoopTest(SwerveModuleController* mod, SwerveTestMode mode) {
    if (!mod || mode == SWERVE_TEST_NONE) return;
    mod->armed = 1;
    mod->faulted = 0;
    mod->fault_msg[0] = '\0';
    mod->test_mode = mode;
    mod->test_ticks = 0;
    resetLqrState(mod);
}

void swerveLatchFault(SwerveModuleController* mod, const char* reason) {
    if (!mod) return;
    mod->faulted = 1;
    mod->armed = 0;
    mod->test_mode = SWERVE_TEST_NONE;
    mod->test_ticks = 0;
    mod->d1 = 0.0f;
    mod->d2 = 0.0f;
    resetLqrState(mod);
    snprintf(mod->fault_msg, sizeof(mod->fault_msg), "%s", reason ? reason : "FAULT");
    if (mod->motor1) writePwmOutputNeutral(mod->motor1);
    if (mod->motor2) writePwmOutputNeutral(mod->motor2);
    publishModuleTelemetry(mod);
}

void swerveClearFault(SwerveModuleController* mod) {
    if (!mod) return;
    mod->faulted = 0;
    mod->fault_msg[0] = '\0';
}
