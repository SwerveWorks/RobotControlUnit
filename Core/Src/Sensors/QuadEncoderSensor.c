#include "../../Inc/Sensors/QuadEncoderSensor.h"

#ifndef TEST_MODE
#include "stm32f7xx_hal.h"
#endif

static uint16_t readRawTimerCount(EncoderTimer timer) {
#ifdef TEST_MODE
    if ((int)timer < 0 || (int)timer >= NUM_ENCODERS) {
        return 0;
    }
    return encoder_cnt_buffer[timer];
#else
    switch (timer) {
        case ENC_TIM2: return (uint16_t)TIM2->CNT;
        case ENC_TIM3: return (uint16_t)TIM3->CNT;
        case ENC_TIM4: return (uint16_t)TIM4->CNT;
        case ENC_TIM8: return (uint16_t)TIM8->CNT;
        default:       return 0;
    }
#endif
}

void initQuadEncoderSensor(QuadEncoderSensor* enc, const char* name, int hz,
                           EncoderTimer timer, void* child) {
    initSensor(&enc->sensor, name, hz, s_ENCODER, enc);
    enc->timer = timer;
    enc->last = readRawTimerCount(timer);
    enc->position = 0;
    enc->last_delta = 0;
    enc->child = child;
    enc->telem_pos = registerTelemetrySignal(name, TELEMETRY_SENSOR, UNIT_DIMENSIONLESS,
                                             100, -1000000.0f, 1000000.0f);
}

int16_t getQuadEncoderReading(QuadEncoderSensor* enc) {
    uint16_t now = readRawTimerCount(enc->timer);
    int16_t delta = (int16_t)(now - enc->last);
    enc->last = now;
    enc->position += delta;
    enc->last_delta = delta;
    if (enc->telem_pos) {
        sendTelemetryValue(enc->telem_pos, (float)enc->position);
    }
    return delta;
}

void resetQuadEncoderPosition(QuadEncoderSensor* enc) {
    enc->last = readRawTimerCount(enc->timer);
    enc->position = 0;
    enc->last_delta = 0;
}
