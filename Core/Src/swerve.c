/* Differential swerve LQR with UART dashboard, STM32F767ZI, 100 Hz.
 * PWM : PE11 motor 1, PE13 motor 2 | ENC : PA6+PA7, PA0+PB3
 * UART: USART3 (ST-LINK COM port), 115200. Use PuTTY or Tera Term (ANSI).  */
#include "stm32f7xx_hal.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define M1_SIGN         1.0f     /* flip if motor direction is wrong       */
#define M2_SIGN        -1.0f    /* motor 2 is mirrored */
#define E1_SIGN         1.0f     /* flip so +duty gives +counts            */
#define E2_SIGN        -1.0f
#define COUNTS_PER_REV  292.1f   /* 28 * 2.89 * 3.61 (12:1 nominal)        */
#define STEER_RATIO     5.8333f     /* gearbox revs per pivot rev: VERIFY     */
#define WHEEL_RATIO     1.1667f     /* gearbox revs per wheel rev: VERIFY     */

#define DT        0.01f
#define PI_F      3.14159265f
#define DRIVE_MAX 36.0f
#define DEADBAND  0.00873f
#define TEST_DUTY 0.4f
static const float Ks[3] = {5.6033f, 0.2181f, 0.3163f};
static const float Kd[3] = {0.0537f, 0.2437f, 0.2863f};

#define ticks HAL_GetTick()   /* 1 ms tick from the HAL */

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float wrap(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

/* mode: 1 input, 2 alternate function */
static void pin(GPIO_TypeDef *p, int n, int mode, int af, int pull) {
    p->MODER = (p->MODER & ~(3u << 2*n)) | ((uint32_t)mode << 2*n);
    p->PUPDR = (p->PUPDR & ~(3u << 2*n)) | ((uint32_t)pull << 2*n);
    p->AFR[n/8] = (p->AFR[n/8] & ~(0xFu << 4*(n%8))) | ((uint32_t)af << 4*(n%8));
}

static void configure_pins(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN |
                    RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_USART3EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    __DSB();
    pin(GPIOE, 11, 2, 1, 0);  pin(GPIOE, 13, 2, 1, 0);
    pin(GPIOA, 6, 2, 2, 1);
    pin(GPIOA, 7, 2, 2, 1);   /* encoder 1 B on D11. PB5: pin(GPIOB, 5, 2, 2, 1) */
    pin(GPIOA, 0, 2, 1, 1);   pin(GPIOB, 3, 2, 1, 1);
    pin(GPIOD, 8, 2, 7, 0);   pin(GPIOD, 9, 2, 7, 1);
    pin(GPIOC, 13, 1, 0, 0);
}

static void encoder_init(TIM_TypeDef *t, uint32_t arr) {
    t->ARR = arr;
    t->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 |
               (3u << TIM_CCMR1_IC1F_Pos) | (3u << TIM_CCMR1_IC2F_Pos);
    t->SMCR = 3;                      /* count all 4 edges */
    t->CR1 = TIM_CR1_CEN;
}

static void set_motors(float d1, float d2) {   /* 1500 +/- 1000 us */
    TIM1->CCR2 = (uint32_t)(1500.0f + 1000.0f * clampf(M1_SIGN * d1, -1, 1));
    TIM1->CCR3 = (uint32_t)(1500.0f + 1000.0f * clampf(M2_SIGN * d2, -1, 1));
}

static void pwm_init(void) {
    TIM1->PSC = 16 - 1;               /* 1 us per count */
    TIM1->ARR = 10000 - 1;            /* 100 Hz */
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
    set_motors(0, 0);
    TIM1->CCER = TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_CEN;
}

/* Non-blocking UART: queued here, moved to the hardware by uart_pump() */
#define TXN 4096u
#define RXN 64u
static char txq[TXN], rxq[RXN];
static uint32_t txh, txt, rxh, rxt;

static void uart_puts(const char *s) {
    while (*s && txh - txt < TXN) txq[txh++ % TXN] = *s++;
}
static void uart_pump(void) {
    if (txh != txt && (USART3->ISR & USART_ISR_TXE)) USART3->TDR = txq[txt++ % TXN];
    if (USART3->ISR & USART_ISR_ORE) USART3->ICR = USART_ICR_ORECF;
    if (USART3->ISR & USART_ISR_RXNE) {
        char c = (char)USART3->RDR;
        if (rxh - rxt < RXN) rxq[rxh++ % RXN] = c;
    }
}
static int uart_getc(void) { return rxh == rxt ? -1 : (unsigned char)rxq[rxt++ % RXN]; }

/* one-decimal number without float printf; 4 rotating buffers */
static const char *num(float v) {
    static char b[4][16]; static int i;
    int x = (int)(v*10 + (v < 0 ? -0.5f : 0.5f)), m = x < 0 ? -x : x;
    char *p = b[i = (i + 1) % 4];
    snprintf(p, 16, "%s%d.%d", x < 0 ? "-" : "", m/10, m%10);
    return p;
}

/* duty bar, -1..+1, centre is zero */
static const char *bar(float d) {
    static char b[2][24]; static int i;
    char *p = b[i ^= 1];
    int v = (int)(clampf(d, -1, 1)*10);
    for (int j = 0; j < 21; j++) {
        int o = j - 10;
        p[j] = o == 0 ? '|' : ((o > 0 && o <= v) || (o < 0 && o >= v)) ? '#' : '.';
    }
    p[21] = 0;
    return p;
}

static void line(const char *s) { uart_puts(s); uart_puts("\x1b[K\r\n"); }

static void dashboard(const char *state, const char *msg, const char *cmd,
                      float ang_ref, float ang, float rate, float spd_ref, float spd,
                      float d1, float d2) {
    const float DEG = 180.0f/PI_F;
    char b[128];
    uart_puts("\x1b[H");
    line("=============== SWERVE MODULE ===============");
    snprintf(b, sizeof b, " State : %s", state);                          line(b);
    line("");
    line("             target     actual");
    snprintf(b, sizeof b, " Pivot deg %8s   %8s", num(ang_ref*DEG), num(wrap(ang)*DEG)); line(b);
    snprintf(b, sizeof b, " Pivot deg/s            %8s", num(rate*DEG));  line(b);
    snprintf(b, sizeof b, " Wheel rad/s %6s   %8s", num(spd_ref), num(spd)); line(b);
    line("");
    snprintf(b, sizeof b, " M1 %s %6s %%", bar(d1), num(d1*100));         line(b);
    snprintf(b, sizeof b, " M2 %s %6s %%", bar(d2), num(d2*100));         line(b);
    line("");
    snprintf(b, sizeof b, " ENC1 count %6u   A(PA6)=%d  B(PA7)=%d", (unsigned)TIM3->CNT,
             (int)((GPIOA->IDR >> 6) & 1), (int)((GPIOA->IDR >> 7) & 1));    line(b);
    snprintf(b, sizeof b, " ENC2 count %6ld   A(PA0)=%d  B(PB3)=%d", (long)(int32_t)TIM2->CNT,
             (int)(GPIOA->IDR & 1), (int)((GPIOB->IDR >> 3) & 1));            line(b);
    line("");
    line(" e arm   SPACE stop   0 wheel zero   c clear screen");
    line(" a/d pivot -/+15 deg      w/s wheel +/-1 rad/s");
    line(" t90 ENTER  pivot target  v5 ENTER  wheel target");
    line(" 1 pivot test   2 wheel test   l CSV log on/off");
    line("");
    snprintf(b, sizeof b, " Msg : %s", msg);                              line(b);
    snprintf(b, sizeof b, " > %s", cmd);                                  line(b);
}

/* controller state */
static float us_prev, ud_prev, integ;

static void controller(float ang_ref, float spd_ref, float ang, float rate, float spd,
                       float *d1, float *d2) {
    float err = wrap(ang - ang_ref);
    if (fabsf(err) > PI_F/2) { err = wrap(err + PI_F); spd_ref = -spd_ref; }
    spd_ref = clampf(spd_ref, -DRIVE_MAX, DRIVE_MAX);

    float us = -(Ks[0]*err + Ks[1]*rate + Ks[2]*us_prev);
    if (fabsf(err) < DEADBAND && fabsf(rate) < 0.3f) us = 0;
    us = clampf(us, -1, 1);

    float e = spd - spd_ref, ff = spd_ref / DRIVE_MAX;
    float ud = ff - (Kd[0]*e + Kd[1]*(ud_prev - ff) + Kd[2]*integ);
    float lim = 1.0f - fabsf(us);
    float sat = clampf(ud, -lim, lim);
    if (ud == sat || e*ud > 0) integ += e * DT;

    us_prev = us; ud_prev = sat;
    *d1 = us + sat; *d2 = us - sat;
}

void swerve_run(void) {
    HAL_RCC_DeInit();             /* back to 16 MHz HSI, keeps 1 ms tick */
    SCB->CPACR |= (0xFu << 20);  __DSB(); __ISB();   /* FPU */
    configure_pins();
    USART3->CR1 = 0;              /* allow BRR change if already set up */
    USART3->BRR = 139;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    encoder_init(TIM3, 0xFFFF);
    encoder_init(TIM2, 0xFFFFFFFF);
    pwm_init();
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;  /* pause in debugger */

    IWDG->KR = 0x5555; IWDG->PR = 1; IWDG->RLR = 400;   /* about 100 ms */
    IWDG->KR = 0xCCCC;

    uint16_t last1 = TIM3->CNT;  uint32_t last2 = TIM2->CNT;
    float m1 = 0, m2 = 0, rate = 0, spd = 0, ang_ref = 0, spd_ref = 0;
    int armed = 0, test = 0, n = 0, stall1 = 0, stall2 = 0;
    float d1 = 0, d2 = 0;
    int csv = 0, div = 0;
    int32_t net1 = 0, net2 = 0;
    char cmd[12] = ""; int len = 0;
    static char msg[80] = "ready";
    uint32_t next = ticks;

    uart_puts("\x1b[2J");
    for (;;) {
        while ((int32_t)(ticks - next) < 0) uart_pump();
        next += 10;
        IWDG->KR = 0xAAAA;

        uint16_t c1 = TIM3->CNT;  uint32_t c2 = TIM2->CNT;
        int32_t n1 = (int16_t)(c1 - last1), n2 = (int32_t)(c2 - last2);
        last1 = c1; last2 = c2;
        float q1 = E1_SIGN * n1 * 2*PI_F / COUNTS_PER_REV;
        float q2 = E2_SIGN * n2 * 2*PI_F / COUNTS_PER_REV;
        m1 += q1; m2 += q2;

        float ang = (m1 + m2) / (2*STEER_RATIO);
        rate += 0.5f * ((q1 + q2) / (2*STEER_RATIO*DT) - rate);
        spd  += 0.5f * ((q1 - q2) / (2*WHEEL_RATIO*DT) - spd);

        int k;
        while ((k = uart_getc()) >= 0) {
            if (k == ' ') { armed = test = len = 0; cmd[0] = 0; strcpy(msg, "stopped"); continue; }
            if (len) {                              /* typing a t.. or v.. command */
                if (k == '\r' || k == '\n') {
                    float v = (float)atoi(cmd + 1);
                    if (cmd[0] == 't') ang_ref = wrap(v * PI_F/180);
                    else spd_ref = clampf(v, -DRIVE_MAX, DRIVE_MAX);
                    snprintf(msg, sizeof msg, armed ? "set %s" : "set %s (press e, which resets targets)", cmd);
                    len = 0;
                } else if ((k == 8 || k == 127)) len--;
                else if (len < 8 && ((k >= '0' && k <= '9') || (k == '-' && len == 1))) cmd[len++] = k;
                cmd[len] = 0;
                continue;
            }
            if (k == 't' || k == 'v') { cmd[0] = k; cmd[1] = 0; len = 1; }
            if ((k == 'e' && !armed) || ((k == '1' || k == '2') && !test)) {
                armed = 1; test = (k == 'e') ? 0 : k - '0'; n = 0;
                ang_ref = wrap(ang); spd_ref = 0; stall1 = stall2 = 0;
                us_prev = ud_prev = integ = 0;
                strcpy(msg, test ? "test running" : "armed, holding position");
            }
            if (k == 'a') ang_ref = wrap(ang_ref - PI_F/12);
            if (k == 'd') ang_ref = wrap(ang_ref + PI_F/12);
            if (k == 'w') spd_ref = clampf(spd_ref + 1, -DRIVE_MAX, DRIVE_MAX);
            if (k == 's') spd_ref = clampf(spd_ref - 1, -DRIVE_MAX, DRIVE_MAX);
            if (k == '0') spd_ref = 0;
            if (k == 'c') uart_puts("\x1b[2J");
            if (k == 'l') { csv = !csv; uart_puts("\x1b[2J\x1b[H"); if (csv) uart_puts("ms,ang,rate,spd,d1,d2\r\n"); }
        }
        if (GPIOC->IDR & (1u << 13)) { armed = test = 0; strcpy(msg, "stopped by button"); }

        /* dead encoder or stalled motor: high duty (last cycle) but no counts */
        if (armed && fabsf(d1) > 0.3f) { stall1++; net1 += n1; } else stall1 = net1 = 0;
        if (armed && fabsf(d2) > 0.3f) { stall2++; net2 += n2; } else stall2 = net2 = 0;
        int bad1 = stall1 >= 30 && labs(net1) < 20, bad2 = stall2 >= 30 && labs(net2) < 20;
        if (stall1 >= 30) stall1 = net1 = 0;
        if (stall2 >= 30) stall2 = net2 = 0;
        if (bad1 || bad2) {
            armed = test = 0;
            snprintf(msg, sizeof msg, "FAULT: %s not counting (wiring/stall)", bad1 ? "ENC1" : "ENC2");
        }

        d1 = d2 = 0;
        if (armed && test) {
            d1 = TEST_DUTY; d2 = (test == 1) ? TEST_DUTY : -TEST_DUTY;
            if (++n > 100) { int test_was = test; armed = 0; test = 0; d1 = d2 = 0; snprintf(msg, sizeof msg, "test %d done: pivot %s rad/s, wheel %s rad/s", test_was, num(rate), num(spd)); }
        } else if (armed) {
            controller(ang_ref, spd_ref, ang, rate, spd, &d1, &d2);
        }
        set_motors(d1, d2);

        ++div;
        if (csv) {                       /* every cycle in tests, else 10 Hz */
            if (armed && (test || div % 10 == 0)) {
                char b[96];
                snprintf(b, sizeof b, "%lu,%d,%d,%d,%d,%d\r\n", (unsigned long)ticks,
                         (int)(ang*1000), (int)(rate*1000), (int)(spd*1000),
                         (int)(d1*1000), (int)(d2*1000));
                uart_puts(b);
            }
        } else if (div % 20 == 0 && txh == txt) {       /* 5 Hz */
            dashboard(test ? "TEST" : armed ? "ARMED" : "DISARMED", msg, cmd,
                      ang_ref, ang, rate, spd_ref, spd, d1, d2);
        }
    }
}
