#ifndef SWERVEWORKS_PWMOUTPUT_H
#define SWERVEWORKS_PWMOUTPUT_H

#include <stdint.h>

#include "Output.h"
#include "../Utils/Constants.h"
#include "../Utils/Telemetry.h"

// TIM1 PWM channels driving the four REV SPARKmini motor controllers
// (1 us/tick, 100 Hz period, 500-2500 us pulse, 1500 us neutral).
typedef enum {
    PWM_MOTOR_1 = 0, // TIM1_CH1 (PE9,  Module 2)
    PWM_MOTOR_2 = 1, // TIM1_CH2 (PE11, Module 1)
    PWM_MOTOR_3 = 2, // TIM1_CH3 (PE13, Module 1)
    PWM_MOTOR_4 = 3, // TIM1_CH4 (PE14, Module 2)
} PwmChannel;

typedef struct {
    Output output;
    PwmChannel channel;     // Hardware TIM1 channel bound to this output
    float last_duty;        // Clamped duty in [-1.0, +1.0]
    uint32_t last_pulse_us;      // Commanded pulse width in microseconds
    TelemetrySignal* telem_duty; // Telemetry signal for commanded duty (%)
} PwmOutput;

#ifdef TEST_MODE
// Captured normalized duty and pulse width (us) for host SIL unit tests
extern float pwm_out_buffer[NUM_PWM_OUTPUTS];
extern uint32_t pwm_pulse_us_buffer[NUM_PWM_OUTPUTS];
#endif

/**
 * @brief Initializes a PWM output and commands safe neutral (1500 us).
 *
 * @param pwm     Pointer to the PwmOutput structure to initialize.
 * @param name    Pointer to a string containing the name of the output.
 * @param hz      The frequency in Hertz at which the output operates.
 * @param channel TIM1 PWM channel bound to this output (per PwmChannel).
 */
void initPwmOutput(PwmOutput* pwm, const char* name, int hz, PwmChannel channel);

/**
 * @brief Writes a normalized motor duty command to the PWM output.
 *
 * @param output Pointer to the PwmOutput structure.
 * @param duty   Normalized duty in [-1.0, +1.0], mapped to 500..2500 us.
 * @return int _SUCCESS if written, _FAILURE if output or channel is invalid.
 */
int writePwmOutputData(PwmOutput* output, float duty);

/**
 * @brief Commands safe neutral output (0.0 duty / 1500 us) on the PWM channel.
 *
 * @param output Pointer to the PwmOutput structure.
 * @return int _SUCCESS if written, _FAILURE if output or channel is invalid.
 */
int writePwmOutputNeutral(PwmOutput* output);

#endif // SWERVEWORKS_PWMOUTPUT_H
