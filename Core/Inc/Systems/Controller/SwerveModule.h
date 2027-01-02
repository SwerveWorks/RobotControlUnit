#ifndef SWERVEWORKS_SWERVEMODULE_H
#define SWERVEWORKS_SWERVEMODULE_H

#include <stdint.h>

#include "../ControllerSystem.h"
#include "ChassisController.h"
#include "../../Sensors/QuadEncoderSensor.h"
#include "../../Sensors/DigitalSensor.h"
#include "../../Outputs/PwmOutput.h"
#include "../../Utils/Telemetry.h"

#define SWERVE_PI_F 3.14159265f

// Open-loop bench characterization modes (1 s duration at test_duty)
typedef enum {
    SWERVE_TEST_NONE  = 0,
    SWERVE_TEST_PIVOT = 1, // Open-loop +duty/+duty for 1 s
    SWERVE_TEST_WHEEL = 2, // Open-loop +duty/-duty for 1 s
} SwerveTestMode;

// Static hardware polarity, gearing, and discrete LQR tuning for one module
typedef struct {
    float m1_sign;        // +1.0f or -1.0f
    float m2_sign;        // -1.0f (mirrored motor 2)
    float e1_sign;        // +1.0f or -1.0f
    float e2_sign;        // -1.0f (mirrored encoder 2)
    float counts_per_rev; // 292.1f (UltraPlanetary 3:1 + 4:1)
    float steer_ratio;    // 5.8333f ((28/12) * (80/32))
    float wheel_ratio;    // 1.1667f (steer_ratio * (8/40))
    float dt;             // 0.01f (100 Hz)
    float drive_max;      // 36.0f rad/s
    float deadband;       // 0.00873f rad (~0.5 deg)
    float test_duty;      // 0.4f open-loop test duty
    float Ks[3];          // Steering LQR gains: [ang_err, rate, prev_us]
    float Kd[3];          // Drive LQR gains:    [spd_err, prev_ud - ff, integ]
} SwerveModuleConfig;

// Downstream differential swerve module controller (RM-VCU pull model).
// Always pulls its validated (ang_ref, spd_ref) and arm state from ChassisController.
//
// Execution flow on each 100 Hz UPDATE(&mod.base.system.updateable) via c_defaultUpdate:
//   Phase 1 - updateSwerveModule()       : read encoders -> pull target from chassis -> run LQR
//   Phase 2 - c_defaultSafety()          : run EncoderStallMonitor -> swerveLatchFault() on fault
//   Phase 3 - writeSwerveModuleOutputs() : runs ONLY when c_validated -> write PWM (or neutral if disarmed)
typedef struct {
    ControllerSystem base;
    SwerveModuleConfig cfg;

    // Upstream chassis controller (single source of truth for targets and arm state)
    const ChassisController* chassis;
    int module_idx;

    // Hardware / TEST_MODE handles
    QuadEncoderSensor* enc1;
    QuadEncoderSensor* enc2;
    PwmOutput* motor1;
    PwmOutput* motor2;
    DigitalSensor* hall_sensor; // Optional A3144 homing input (may be NULL)

    // Kinematics & encoder state
    float m1_rad;
    float m2_rad;
    float angle;       // Pivot angle (rad, unwrapped)
    float rate;        // Filtered pivot angular velocity (rad/s)
    float speed;       // Filtered wheel angular velocity (rad/s)
    int16_t last_n1;   // Raw encoder 1 delta from latest cycle
    int16_t last_n2;   // Raw encoder 2 delta from latest cycle

    // Pulled targets & LQR controller state
    float ang_ref;     // Target pivot angle (rad)
    float spd_ref;     // Target wheel speed (rad/s)
    float us_prev;
    float ud_prev;
    float integ;

    // Computed motor duties (pre-motor-sign)
    float d1;
    float d2;
    float prev_d1;     // Duty from previous cycle (inspected by EncoderStallMonitor)
    float prev_d2;

    // Mode & fault state
    int armed;
    SwerveTestMode test_mode;
    int test_ticks;
    int faulted;
    char fault_msg[64];

    // Telemetry signals (10 Hz throttled)
    TelemetrySignal* telem_ang;
    TelemetrySignal* telem_ang_ref;
    TelemetrySignal* telem_rate;
    TelemetrySignal* telem_spd;
    TelemetrySignal* telem_spd_ref;
    TelemetrySignal* telem_armed;
    TelemetrySignal* telem_faulted;
} SwerveModuleController;

/**
 * @brief Returns the default bench-validated module configuration matching swerve_lqr.py.
 *
 * @return SwerveModuleConfig Default configuration struct.
 */
SwerveModuleConfig swerveModuleDefaultConfig(void);

/**
 * @brief Wraps an angle in radians into (-pi, pi].
 *
 * @param a Input angle in radians.
 * @return float Wrapped angle in (-pi, pi].
 */
float swerveWrapAngle(float a);

/**
 * @brief Initializes a differential swerve module controller bound to a ChassisController.
 *
 * @param mod         Pointer to the SwerveModuleController structure to initialize.
 * @param name        Name of the controller system.
 * @param cfg         Pointer to module configuration (NULL uses defaults).
 * @param chassis     Pointer to upstream ChassisController to pull targets from.
 * @param module_idx  Index of this module in the upstream chassis.
 * @param enc1        Pointer to encoder 1 sensor.
 * @param enc2        Pointer to encoder 2 sensor.
 * @param motor1      Pointer to motor 1 PWM output.
 * @param motor2      Pointer to motor 2 PWM output.
 * @param hall_sensor Pointer to optional A3144 homing Hall sensor (may be NULL).
 */
void initSwerveModule(SwerveModuleController* mod, const char* name,
                      const SwerveModuleConfig* cfg,
                      const ChassisController* chassis, int module_idx,
                      QuadEncoderSensor* enc1, QuadEncoderSensor* enc2,
                      PwmOutput* motor1, PwmOutput* motor2,
                      DigitalSensor* hall_sensor);

/**
 * @brief Starts a 1-second open-loop pivot or wheel characterization test.
 *
 * @param mod  Pointer to the SwerveModuleController structure.
 * @param mode Open-loop test mode (SWERVE_TEST_PIVOT or SWERVE_TEST_WHEEL).
 */
void swerveStartOpenLoopTest(SwerveModuleController* mod, SwerveTestMode mode);

/**
 * @brief Latches a safety fault, disarms the module, and immediately writes neutral PWM.
 *        Called by attached MonitorSystems (e.g. EncoderStallMonitor) on fault.
 *
 * @param mod    Pointer to the SwerveModuleController structure.
 * @param reason Human-readable fault message (defaults to "FAULT" if NULL).
 */
void swerveLatchFault(SwerveModuleController* mod, const char* reason);

/**
 * @brief Clears a latched safety fault so the module may re-arm when chassis is armed.
 *
 * @param mod Pointer to the SwerveModuleController structure.
 */
void swerveClearFault(SwerveModuleController* mod);

#endif // SWERVEWORKS_SWERVEMODULE_H
