#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TEST_EQUAL_EPSILON 0.005
#include "../../Test/test.h"

#include "../../../Inc/Outputs/PwmOutput.h"
#include "../../../Inc/Sensors/DigitalSensor.h"
#include "../../../Inc/Sensors/QuadEncoderSensor.h"
#include "../../../Inc/Systems/Controller/ChassisController.h"
#include "../../../Inc/Systems/Controller/SwerveModule.h"
#include "../../../Inc/Systems/Monitor/CommandTimeoutMonitor.h"
#include "../../../Inc/Systems/Monitor/EncoderStallMonitor.h"
#include "../../../Inc/Systems/Monitor/EstopMonitor.h"
#include "../../../Inc/Utils/Common.h"
#include "../../../Inc/Utils/Constants.h"
#include "../../../Inc/Utils/MessageFormat.h"
#include "../../../Inc/Utils/Telemetry.h"

/* TEST_MODE hardware stub buffers */
uint8_t  digital_in_buffer[NUM_DIGITAL_INPUTS];
uint8_t  digital_out_buffer[NUM_DIGITAL_OUTPUTS];
uint16_t encoder_cnt_buffer[NUM_ENCODERS];
float    pwm_out_buffer[NUM_PWM_OUTPUTS];
uint32_t pwm_pulse_us_buffer[NUM_PWM_OUTPUTS];
static uint32_t sim_tick_ms = 0;

/* TEST_MODE stubs required by Telemetry.c / Units.c */
uint32_t HAL_GetTick(void) {
    return sim_tick_ms;
}

void sendMessage(const char* source, MessageType type, const char* format, ...) {
    (void)source;
    (void)type;
    (void)format;
}

int sendMessageSync(const char* source, MessageType type, const char* format, ...) {
    (void)source;
    (void)type;
    (void)format;
    return 0;
}

static void resetStubBuffers(void) {
    sim_tick_ms = 0;
    initTelemetry();
    memset(digital_in_buffer, 0, sizeof(digital_in_buffer));
    memset(digital_out_buffer, 0, sizeof(digital_out_buffer));
    memset(encoder_cnt_buffer, 0, sizeof(encoder_cnt_buffer));
    memset(pwm_out_buffer, 0, sizeof(pwm_out_buffer));
    for (int i = 0; i < NUM_PWM_OUTPUTS; i++) {
        pwm_pulse_us_buffer[i] = (uint32_t)PWM_NEUTRAL_US;
    }
}

static ChassisCommand makeTwistCmd(float vx, float vy, float omega) {
    ChassisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = CHASSIS_MODE_TWIST;
    cmd.data.twist.vx = vx;
    cmd.data.twist.vy = vy;
    cmd.data.twist.omega = omega;
    return cmd;
}

static ChassisCommand makeDirectCmd(int idx, float ang_ref, float spd_ref) {
    ChassisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = CHASSIS_MODE_DIRECT;
    cmd.data.direct.module_idx = idx;
    cmd.data.direct.ang_ref = ang_ref;
    cmd.data.direct.spd_ref = spd_ref;
    return cmd;
}

/* Simulates one 100 Hz RTOS tick: update upstream chassis, then downstream modules */
static int runCycle(ChassisController* ch, SwerveModuleController* m0,
                    SwerveModuleController* m1, uint32_t now_ms) {
    chassisSetTimestamp(ch, now_ms);
    int r_ch = UPDATE(&ch->base.system.updateable);
    int r_m0 = UPDATE(&m0->base.system.updateable);
    int r_m1 = UPDATE(&m1->base.system.updateable);
    return (r_ch == _SUCCESS && r_m0 == _SUCCESS && r_m1 == _SUCCESS) ? _SUCCESS : _FAILURE;
}

int main(void) {
    /* 1. QuadEncoderSensor 16-bit rollover */
    TEST(QuadEncoderRollover, {
        resetStubBuffers();
        encoder_cnt_buffer[ENC_TIM3] = 65530;

        QuadEncoderSensor enc;
        initQuadEncoderSensor(&enc, "ENC1", 100, ENC_TIM3, NULL);

        // Positive rollover: 65530 -> 5 = +11 counts
        encoder_cnt_buffer[ENC_TIM3] = 5;
        int16_t d1 = getQuadEncoderReading(&enc);
        ASSERT_EQ((float)d1, 11.0f, "pos rollover delta", "11");
        ASSERT_EQ((float)enc.position, 11.0f, "pos rollover position", "11");

        // Negative rollover: 5 -> 65530 = -11 counts
        encoder_cnt_buffer[ENC_TIM3] = 65530;
        int16_t d2 = getQuadEncoderReading(&enc);
        ASSERT_EQ((float)d2, -11.0f, "neg rollover delta", "-11");
        ASSERT_EQ((float)enc.position, 0.0f, "neg rollover position", "0");

        resetQuadEncoderPosition(&enc);
        ASSERT_EQ((float)enc.position, 0.0f, "reset position", "0");
    });

    /* 2. PwmOutput duty-to-microsecond scaling and clamping */
    TEST(PwmOutputScaling, {
        resetStubBuffers();
        PwmOutput m;
        initPwmOutput(&m, "M1", 100, PWM_MOTOR_1);
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_1], 1500.0f, "init neutral", "1500");

        writePwmOutputData(&m, 1.0f);
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_1], 2500.0f, "full fwd", "2500");

        writePwmOutputData(&m, -1.0f);
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_1], 500.0f, "full rev", "500");

        writePwmOutputData(&m, 2.5f);
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_1], 2500.0f, "clamped +2.5", "2500");

        writePwmOutputData(&m, -3.0f);
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_1], 500.0f, "clamped -3.0", "500");

        writePwmOutputNeutral(&m);
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_1], 1500.0f, "neutral", "1500");
    });

    /* 3. SwerveModuleController LQR vs swerve_lqr.py reference values (via ChassisController DIRECT mode) */
    TEST(SwerveLqrMatchesPython, {
        resetStubBuffers();
        QuadEncoderSensor e1;
        QuadEncoderSensor e2;
        PwmOutput m1;
        PwmOutput m2;
        DigitalSensor estop;
        initQuadEncoderSensor(&e1, "M1_E1", 100, ENC_TIM3, NULL);
        initQuadEncoderSensor(&e2, "M1_E2", 100, ENC_TIM2, NULL);
        initPwmOutput(&m1, "M1_PWM1", 100, PWM_MOTOR_2);
        initPwmOutput(&m2, "M1_PWM2", 100, PWM_MOTOR_3);
        initDigitalSensor(&estop, "ESTOP", 100, 2, NULL);

        ChassisController ch;
        ChassisConfig ccfg = chassisDefaultConfig();
        ccfg.num_modules = 1;
        initChassisController(&ch, "CHASSIS_BENCH", 100, &ccfg);

        EstopMonitor estop_mon;
        initEstopMonitor(&estop_mon, "ESTOP_MON", 100, &ch, &estop, 1);
        ch.base.addMonitor(&ch.base, &estop_mon.base);

        SwerveModuleController mod;
        SwerveModuleConfig cfg = swerveModuleDefaultConfig();
        initSwerveModule(&mod, "SWERVE_1", &cfg, &ch, 0, &e1, &e2, &m1, &m2, NULL);

        EncoderStallMonitor stall;
        initEncoderStallMonitor(&stall, "STALL_1", 100, &mod);
        mod.base.addMonitor(&mod.base, &stall.base);

        // Disarmed: outputs must remain neutral
        ASSERT_OK(UPDATE(&ch.base.system.updateable) == _SUCCESS, "disarmed chassis update");
        ASSERT_OK(UPDATE(&mod.base.system.updateable) == _SUCCESS, "disarmed module update");
        ASSERT_EQ(pwm_out_buffer[PWM_MOTOR_2], 0.0f, "disarmed m1 duty", "0.0");
        ASSERT_EQ(pwm_out_buffer[PWM_MOTOR_3], 0.0f, "disarmed m2 duty", "0.0");

        // Arm and command ang_ref=0.1 rad, spd_ref=10.0 rad/s (matches swerve_lqr.py)
        chassisArm(&ch, 0);
        ChassisCommand cmd1 = makeDirectCmd(0, 0.1f, 10.0f);
        ASSERT_OK(chassisSetCommand(&ch, &cmd1, 10) == _SUCCESS, "set LQR target");
        ASSERT_OK(UPDATE(&ch.base.system.updateable) == _SUCCESS, "chassis update");
        ASSERT_OK(UPDATE(&mod.base.system.updateable) == _SUCCESS, "module LQR update");
        ASSERT_EQ(mod.d1, 1.0f, "steering-priority d1", "1.0");
        ASSERT_EQ(mod.d2, 0.12066f, "steering-priority d2", "0.1207");
        ASSERT_EQ(pwm_out_buffer[PWM_MOTOR_2], 1.0f, "m1 signed pwm", "1.0");
        ASSERT_EQ(pwm_out_buffer[PWM_MOTOR_3], -0.12066f, "m2 signed pwm", "-0.1207");

        // Disarm & re-arm to reset LQR state, then test deadband (< 0.5 deg = 0.00873 rad)
        chassisDisarm(&ch, "reset");
        UPDATE(&ch.base.system.updateable);
        UPDATE(&mod.base.system.updateable);
        chassisArm(&ch, 20);
        ChassisCommand cmd2 = makeDirectCmd(0, 0.004f, 0.0f);
        chassisSetCommand(&ch, &cmd2, 20);
        ASSERT_OK(UPDATE(&ch.base.system.updateable) == _SUCCESS, "deadband chassis update");
        ASSERT_OK(UPDATE(&mod.base.system.updateable) == _SUCCESS, "deadband module update");
        ASSERT_EQ(mod.us_prev, 0.0f, "deadband us", "0.0");
        ASSERT_EQ(mod.d1, 0.0f, "deadband d1", "0.0");

        // >90 deg wheel reversal: ang_ref = 2.5 rad, spd_ref = 6.0 rad/s
        chassisDisarm(&ch, "reset");
        UPDATE(&ch.base.system.updateable);
        UPDATE(&mod.base.system.updateable);
        chassisArm(&ch, 30);
        ChassisCommand cmd3 = makeDirectCmd(0, 2.5f, 6.0f);
        chassisSetCommand(&ch, &cmd3, 30);
        ASSERT_OK(UPDATE(&ch.base.system.updateable) == _SUCCESS, "reversal chassis update");
        ASSERT_OK(UPDATE(&mod.base.system.updateable) == _SUCCESS, "reversal module update");
        ASSERT_EQ(mod.d1, -1.0f, "reversal d1", "-1.0");
        ASSERT_EQ(mod.d2, -1.0f, "reversal d2", "-1.0");
    });

    /* 4. ChassisController explicit mode switch, unified command, and pull-model IK */
    TEST(ChassisPullModelAndInverseKinematics, {
        resetStubBuffers();
        QuadEncoderSensor e1;
        QuadEncoderSensor e2;
        QuadEncoderSensor e3;
        QuadEncoderSensor e4;
        PwmOutput m1;
        PwmOutput m2;
        PwmOutput m3;
        PwmOutput m4;
        DigitalSensor estop;
        initQuadEncoderSensor(&e1, "E1", 100, ENC_TIM3, NULL);
        initQuadEncoderSensor(&e2, "E2", 100, ENC_TIM2, NULL);
        initQuadEncoderSensor(&e3, "E3", 100, ENC_TIM4, NULL);
        initQuadEncoderSensor(&e4, "E4", 100, ENC_TIM8, NULL);
        initPwmOutput(&m1, "M2", 100, PWM_MOTOR_2);
        initPwmOutput(&m2, "M3", 100, PWM_MOTOR_3);
        initPwmOutput(&m3, "M1", 100, PWM_MOTOR_1);
        initPwmOutput(&m4, "M4", 100, PWM_MOTOR_4);
        initDigitalSensor(&estop, "ESTOP", 100, 2, NULL);

        ChassisController ch;
        ChassisConfig ccfg = chassisDefaultConfig();
        initChassisController(&ch, "CHASSIS", 100, &ccfg);

        EstopMonitor estop_mon;
        CommandTimeoutMonitor to_mon;
        initEstopMonitor(&estop_mon, "ESTOP_MON", 100, &ch, &estop, 1);
        initCommandTimeoutMonitor(&to_mon, "TO_MON", 100, &ch, 250);
        ch.base.addMonitor(&ch.base, &estop_mon.base);
        ch.base.addMonitor(&ch.base, &to_mon.base);

        // Downstream modules pull from upstream chassis
        SwerveModuleController mod0;
        SwerveModuleController mod1;
        SwerveModuleConfig mcfg = swerveModuleDefaultConfig();
        initSwerveModule(&mod0, "MOD1", &mcfg, &ch, 0, &e1, &e2, &m1, &m2, NULL);
        initSwerveModule(&mod1, "MOD2", &mcfg, &ch, 1, &e3, &e4, &m3, &m4, NULL);

        EncoderStallMonitor st0;
        EncoderStallMonitor st1;
        initEncoderStallMonitor(&st0, "ST0", 100, &mod0);
        initEncoderStallMonitor(&st1, "ST1", 100, &mod1);
        mod0.base.addMonitor(&mod0.base, &st0.base);
        mod1.base.addMonitor(&mod1.base, &st1.base);

        // Reject TWIST command while in default DIRECT mode
        ChassisCommand bad_twist = makeTwistCmd(0.5f, 0.0f, 0.0f);
        ASSERT_OK(chassisSetCommand(&ch, &bad_twist, 0) == _FAILURE, "reject twist in direct mode");

        // Explicitly switch to TWIST mode; reject DIRECT command while in TWIST mode
        ASSERT_OK(chassisSetMode(&ch, CHASSIS_MODE_TWIST) == _SUCCESS, "switch to twist mode");
        ChassisCommand bad_direct = makeDirectCmd(0, 0.5f, 0.0f);
        ASSERT_OK(chassisSetCommand(&ch, &bad_direct, 0) == _FAILURE, "reject direct in twist mode");

        // Pure forward translation: vx = 0.5 m/s -> wheel speed = 19.685 rad/s
        chassisArm(&ch, 0);
        ChassisCommand fwd = makeTwistCmd(0.5f, 0.0f, 0.0f);
        ASSERT_OK(chassisSetCommand(&ch, &fwd, 10) == _SUCCESS, "accept forward twist");
        ASSERT_OK(runCycle(&ch, &mod0, &mod1, 10) == _SUCCESS, "forward cycle succeeds");
        ASSERT_EQ(mod0.ang_ref, 0.0f, "mod0 fwd angle", "0.0");
        ASSERT_EQ(mod1.ang_ref, 0.0f, "mod1 fwd angle", "0.0");
        ASSERT_EQ(mod0.spd_ref, 19.685f, "mod0 fwd speed", "19.685");
        ASSERT_EQ(mod1.spd_ref, 19.685f, "mod1 fwd speed", "19.685");

        // Pure strafe: vy = 0.5 m/s -> angle = +pi/2
        ChassisCommand strafe = makeTwistCmd(0.0f, 0.5f, 0.0f);
        ASSERT_OK(chassisSetCommand(&ch, &strafe, 20) == _SUCCESS, "accept strafe twist");
        ASSERT_OK(runCycle(&ch, &mod0, &mod1, 20) == _SUCCESS, "strafe cycle succeeds");
        ASSERT_EQ(mod0.ang_ref, SWERVE_PI_F * 0.5f, "mod0 strafe angle", "pi/2");
        ASSERT_EQ(mod1.ang_ref, SWERVE_PI_F * 0.5f, "mod1 strafe angle", "pi/2");

        // Pure spin: omega = 2.0 rad/s, y = (+0.15, -0.15) -> vx = (-0.3, +0.3)
        ChassisCommand spin = makeTwistCmd(0.0f, 0.0f, 2.0f);
        ASSERT_OK(chassisSetCommand(&ch, &spin, 30) == _SUCCESS, "accept spin twist");
        ASSERT_OK(runCycle(&ch, &mod0, &mod1, 30) == _SUCCESS, "spin cycle succeeds");
        ASSERT_EQ(fabsf(mod0.ang_ref), SWERVE_PI_F, "mod0 spin |angle|", "pi");
        ASSERT_EQ(mod1.ang_ref, 0.0f, "mod1 spin angle", "0.0");
        ASSERT_EQ(mod0.spd_ref, 11.811f, "mod0 spin speed", "11.811");
        ASSERT_EQ(mod1.spd_ref, 11.811f, "mod1 spin speed", "11.811");

        // Desaturation: huge vx = 5.0 m/s -> clamped to 36.0 rad/s
        ChassisCommand fast = makeTwistCmd(5.0f, 0.0f, 0.0f);
        ASSERT_OK(chassisSetCommand(&ch, &fast, 40) == _SUCCESS, "accept fast twist");
        ASSERT_OK(runCycle(&ch, &mod0, &mod1, 40) == _SUCCESS, "desat cycle succeeds");
        ASSERT_EQ(mod0.spd_ref, 36.0f, "mod0 desat speed", "36.0");
        ASSERT_EQ(mod1.spd_ref, 36.0f, "mod1 desat speed", "36.0");
    });

    /* 5. All three safety monitors in the RM-VCU pull model */
    TEST(SafetyMonitorsTripAndNeutralize, {
        resetStubBuffers();
        QuadEncoderSensor e1;
        QuadEncoderSensor e2;
        QuadEncoderSensor e3;
        QuadEncoderSensor e4;
        PwmOutput m1;
        PwmOutput m2;
        PwmOutput m3;
        PwmOutput m4;
        DigitalSensor estop;
        initQuadEncoderSensor(&e1, "E1", 100, ENC_TIM3, NULL);
        initQuadEncoderSensor(&e2, "E2", 100, ENC_TIM2, NULL);
        initQuadEncoderSensor(&e3, "E3", 100, ENC_TIM4, NULL);
        initQuadEncoderSensor(&e4, "E4", 100, ENC_TIM8, NULL);
        initPwmOutput(&m1, "M2", 100, PWM_MOTOR_2);
        initPwmOutput(&m2, "M3", 100, PWM_MOTOR_3);
        initPwmOutput(&m3, "M1", 100, PWM_MOTOR_1);
        initPwmOutput(&m4, "M4", 100, PWM_MOTOR_4);
        initDigitalSensor(&estop, "ESTOP", 100, 2, NULL);

        ChassisController ch;
        ChassisConfig ccfg = chassisDefaultConfig();
        initChassisController(&ch, "CHASSIS", 100, &ccfg);

        EstopMonitor estop_mon;
        CommandTimeoutMonitor to_mon;
        initEstopMonitor(&estop_mon, "ESTOP_MON", 100, &ch, &estop, 1);
        initCommandTimeoutMonitor(&to_mon, "TO_MON", 100, &ch, 200);
        ch.base.addMonitor(&ch.base, &estop_mon.base);
        ch.base.addMonitor(&ch.base, &to_mon.base);

        SwerveModuleController mod0;
        SwerveModuleController mod1;
        SwerveModuleConfig mcfg = swerveModuleDefaultConfig();
        initSwerveModule(&mod0, "MOD1", &mcfg, &ch, 0, &e1, &e2, &m1, &m2, NULL);
        initSwerveModule(&mod1, "MOD2", &mcfg, &ch, 1, &e3, &e4, &m3, &m4, NULL);

        EncoderStallMonitor st0;
        EncoderStallMonitor st1;
        initEncoderStallMonitor(&st0, "ST0", 100, &mod0);
        initEncoderStallMonitor(&st1, "ST1", 100, &mod1);
        mod0.base.addMonitor(&mod0.base, &st0.base);
        mod1.base.addMonitor(&mod1.base, &st1.base);

        // (a) E-Stop trips chassis -> downstream modules pull unvalidated state and neutralize PWM
        chassisSetMode(&ch, CHASSIS_MODE_DIRECT);
        chassisArm(&ch, 0);
        ChassisCommand dcmd = makeDirectCmd(0, 0.5f, 0.0f);
        chassisSetCommand(&ch, &dcmd, 10);
        digital_in_buffer[2] = 1;
        ASSERT_OK(runCycle(&ch, &mod0, &mod1, 10) == _FAILURE, "estop trips cycle");
        ASSERT_OK(estop_mon.tripped == 1, "estop flag set");
        ASSERT_OK(ch.armed == 0 && mod0.armed == 0 && mod1.armed == 0, "all disarmed on estop");
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_2], 1500.0f, "estop neutral m2", "1500");

        // (b) Command timeout trips after 200 ms without a fresh command
        digital_in_buffer[2] = 0;
        chassisArm(&ch, 100);
        chassisSetCommand(&ch, &dcmd, 100);
        ASSERT_OK(runCycle(&ch, &mod0, &mod1, 250) == _SUCCESS, "within timeout ok");
        ASSERT_OK(runCycle(&ch, &mod0, &mod1, 350) == _FAILURE, "past timeout trips");
        ASSERT_OK(to_mon.tripped == 1 && ch.armed == 0 && mod0.armed == 0, "timeout disarms all");
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_2], 1500.0f, "timeout neutral m2", "1500");

        // (c) Encoder stall trips after 30 cycles of high duty with zero encoder counts
        resetEncoderStallMonitor(&st0);
        resetEncoderStallMonitor(&st1);
        chassisArm(&ch, 1000);
        int tripped_cycle = -1;
        for (int k = 0; k < 35; k++) {
            uint32_t t = 1000 + (uint32_t)(k * 10);
            chassisSetCommand(&ch, &dcmd, t);
            if (runCycle(&ch, &mod0, &mod1, t) == _FAILURE) {
                tripped_cycle = k;
                break;
            }
        }
        ASSERT_OK(tripped_cycle == 30, "stall trips on 30th high-duty cycle");
        ASSERT_OK(st0.tripped == 1 && mod0.faulted == 1 && mod0.armed == 0, "stall latches fault");
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_2], 1500.0f, "stall neutral m2", "1500");
        ASSERT_EQ((float)pwm_pulse_us_buffer[PWM_MOTOR_3], 1500.0f, "stall neutral m3", "1500");

        // Verify telemetry signals were registered and reflect latest state
        ASSERT_OK(ch.telem_armed != NULL && ch.telem_vx_ref != NULL, "chassis telemetry registered");
        ASSERT_OK(mod0.telem_ang != NULL && mod0.telem_spd_ref != NULL && mod0.telem_faulted != NULL,
                  "module telemetry registered");
        ASSERT_OK(e1.telem_pos != NULL && m1.telem_duty != NULL, "encoder & pwm telemetry registered");
        ASSERT_OK(st0.telem_tripped != NULL && estop_mon.telem_tripped != NULL && to_mon.telem_tripped != NULL,
                  "monitor telemetry registered");
        ASSERT_EQ(mod0.telem_faulted->last_value, 1.0f, "telem faulted = 1", "1.0");
        ASSERT_EQ(st0.telem_tripped->last_value, 1.0f, "telem stall tripped = 1", "1.0");
        ASSERT_EQ(m1.telem_duty->last_value, 0.0f, "telem neutral duty% = 0", "0.0");
    });

    return 0;
}
