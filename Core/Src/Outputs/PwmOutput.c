#include "../../Inc/Outputs/PwmOutput.h"
#include "../../Inc/Utils/Common.h"

#ifndef TEST_MODE
#include "stm32f7xx_hal.h"
#endif

static float clampDuty(float duty) {
    if (duty < -1.0f) return -1.0f;
    if (duty >  1.0f) return  1.0f;
    return duty;
}

void initPwmOutput(PwmOutput* pwm, const char* name, int hz, PwmChannel channel) {
    initOutput(&pwm->output, name, hz, o_PWM);
    pwm->channel = channel;
    pwm->last_duty = 0.0f;
    pwm->last_pulse_us = (uint32_t)PWM_NEUTRAL_US;
    writePwmOutputNeutral(pwm);
}

int writePwmOutputData(PwmOutput* output, float duty) {
    if (!output || (int)output->channel < 0 || (int)output->channel >= NUM_PWM_OUTPUTS) {
        return _FAILURE;
    }

    float clamped = clampDuty(duty);
    uint32_t pulse_us = (uint32_t)(PWM_NEUTRAL_US + PWM_SPAN_US * clamped + 0.5f);
    if (pulse_us < 500u)  pulse_us = 500u;
    if (pulse_us > 2500u) pulse_us = 2500u;

    output->last_duty = clamped;
    output->last_pulse_us = pulse_us;

#ifdef TEST_MODE
    pwm_out_buffer[output->channel] = clamped;
    pwm_pulse_us_buffer[output->channel] = pulse_us;
#else
    switch (output->channel) {
        case PWM_MOTOR_1: TIM1->CCR1 = pulse_us; break;
        case PWM_MOTOR_2: TIM1->CCR2 = pulse_us; break;
        case PWM_MOTOR_3: TIM1->CCR3 = pulse_us; break;
        case PWM_MOTOR_4: TIM1->CCR4 = pulse_us; break;
        default: return _FAILURE;
    }
#endif

    return _SUCCESS;
}

int writePwmOutputNeutral(PwmOutput* output) {
    return writePwmOutputData(output, 0.0f);
}
