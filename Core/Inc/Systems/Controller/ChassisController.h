#ifndef SWERVEWORKS_CHASSISCONTROLLER_H
#define SWERVEWORKS_CHASSISCONTROLLER_H

#include <stdint.h>

#include "../ControllerSystem.h"
#include "../../Utils/Constants.h"
#include "../../Utils/Telemetry.h"

// Operating modes for ChassisController
typedef enum {
    CHASSIS_MODE_DIRECT = 0, // Bench mode: explicit per-module (angle, speed) targets
    CHASSIS_MODE_TWIST  = 1, // Drive mode: (vx, vy, omega) inverse kinematics
} ChassisControlMode;

// Unified command payload accepted by chassisSetCommand().
// cmd.mode must match chassis->mode (use chassisSetMode() to switch explicitly).
typedef struct {
    ChassisControlMode mode;
    union {
        struct {
            float vx;        // Chassis linear X velocity (m/s)
            float vy;        // Chassis linear Y velocity (m/s)
            float omega;     // Chassis angular Z velocity (rad/s)
        } twist;
        struct {
            int module_idx;  // Target module index in [0, num_modules - 1]
            float ang_ref;   // Target pivot angle (rad)
            float spd_ref;   // Target wheel speed (rad/s)
        } direct;
    } data;
} ChassisCommand;

// Static geometry and wheel limits for a robot with num_modules swerve modules
typedef struct {
    int num_modules;                   // Active module count in [1, MAX_SWERVE_MODULES]
    float mod_x[MAX_SWERVE_MODULES];   // Module X offset from robot center (m)
    float mod_y[MAX_SWERVE_MODULES];   // Module Y offset from robot center (m)
    float wheel_radius_m;              // Wheel radius (m), default 0.0254 (2 in dia)
    float max_wheel_rad_s;             // Desaturation limit (rad/s), default 36.0
} ChassisConfig;

// Upstream chassis controller (follows RM-VCU pull model: computes and stores
// validated per-module targets without calling into downstream modules).
typedef struct {
    ControllerSystem base;
    ChassisConfig cfg;

    ChassisControlMode mode;
    int armed;
    int faulted;
    char fault_msg[64];

    // Commanded inputs
    float vx_ref;
    float vy_ref;
    float omega_ref;
    float direct_ang_ref[MAX_SWERVE_MODULES];
    float direct_spd_ref[MAX_SWERVE_MODULES];

    // Validated outputs pulled by downstream SwerveModuleControllers
    float out_ang_ref[MAX_SWERVE_MODULES];
    float out_spd_ref[MAX_SWERVE_MODULES];

    // Command timestamps (ms) used by CommandTimeoutMonitor
    uint32_t now_ms;
    uint32_t last_cmd_ms;

    // Telemetry signals (10 Hz throttled)
    TelemetrySignal* telem_armed;
    TelemetrySignal* telem_mode;
    TelemetrySignal* telem_faulted;
    TelemetrySignal* telem_vx_ref;
    TelemetrySignal* telem_vy_ref;
    TelemetrySignal* telem_omega_ref;
} ChassisController;

/**
 * @brief Returns default 2-module chassis config (0.15 m half-track, 2 in wheel).
 *
 * @return ChassisConfig Default chassis configuration struct.
 */
ChassisConfig chassisDefaultConfig(void);

/**
 * @brief Initializes the upstream chassis controller (starts disarmed in DIRECT mode).
 *
 * @param chassis Pointer to the ChassisController structure to initialize.
 * @param name    Name of the chassis controller system.
 * @param hz      Update frequency in Hertz.
 * @param cfg     Pointer to chassis configuration (NULL uses defaults).
 */
void initChassisController(ChassisController* chassis, const char* name, int hz,
                           const ChassisConfig* cfg);

/**
 * @brief Explicitly switches chassis control mode and zeroes commanded targets.
 *
 * @param chassis Pointer to the ChassisController structure.
 * @param mode    Desired operating mode (CHASSIS_MODE_DIRECT or CHASSIS_MODE_TWIST).
 * @return int _SUCCESS if mode was set, _FAILURE if arguments are invalid.
 */
int chassisSetMode(ChassisController* chassis, ChassisControlMode mode);

/**
 * @brief Arms the chassis and refreshes the command timestamp.
 *
 * @param chassis Pointer to the ChassisController structure.
 * @param now_ms  Current system timestamp in milliseconds.
 */
void chassisArm(ChassisController* chassis, uint32_t now_ms);

/**
 * @brief Immediately disarms the chassis and zeroes commanded targets.
 *
 * @param chassis Pointer to the ChassisController structure.
 * @param reason  Optional human-readable disarm reason (may be NULL).
 */
void chassisDisarm(ChassisController* chassis, const char* reason);

/**
 * @brief Submits a unified command payload if cmd->mode matches chassis->mode.
 *
 * @param chassis Pointer to the ChassisController structure.
 * @param cmd     Pointer to the ChassisCommand payload.
 * @param now_ms  Current system timestamp in milliseconds.
 * @return int _SUCCESS if accepted, _FAILURE if mode mismatches or args invalid.
 */
int chassisSetCommand(ChassisController* chassis, const ChassisCommand* cmd, uint32_t now_ms);

/**
 * @brief Updates the chassis timestamp before UPDATE() (used in TEST_MODE or manual clock).
 *
 * @param chassis Pointer to the ChassisController structure.
 * @param now_ms  Current system timestamp in milliseconds.
 */
void chassisSetTimestamp(ChassisController* chassis, uint32_t now_ms);

/**
 * @brief Pulls the validated target for a module (called by downstream SwerveModuleController).
 *
 * @param chassis    Pointer to the upstream ChassisController.
 * @param module_idx Module index in [0, num_modules - 1].
 * @param ang_out    Output pointer for target pivot angle (rad).
 * @param spd_out    Output pointer for target wheel speed (rad/s).
 * @return int _SUCCESS if chassis is validated, armed, and not faulted; _FAILURE otherwise.
 */
int chassisGetModuleTarget(const ChassisController* chassis, int module_idx,
                           float* ang_out, float* spd_out);

#endif // SWERVEWORKS_CHASSISCONTROLLER_H
