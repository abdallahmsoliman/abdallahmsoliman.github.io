/* 4-DOF arm controller, Nucleo-F446RE.
 *
 * Servos on TIM3 at 50 Hz: PA6 yaw, PA7 shoulder, PB0 elbow, PB1 wrist (separate 6.8 V supply, common ground)
 * USART2 (USB): "g x y z pitch_deg"  move, mm      "o" open   "c" close   "h" home   "d" pick and place demo
 * USART1 PA9 TX / PA10 RX: gripper node (Arduino). It answers "H" holding, "E" closed on nothing, "O" open.
 *   Arduino TX is 5 V: PA10 is 5 V tolerant, no divider needed. */
#include "arm_kin.h"
#include "board.h"
#include "demo_points.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VMAX 1.6f            /* rad/s */
#define AMAX 5.0f            /* rad/s^2 */
#define R2D  57.29578f

/* Servo calibration: pulse at q = 0 and us per rad. Measure with a protractor for every servo. */
static const float us_zero[4] = {1500, 750, 2250, 1650};
static const float us_per_rad[4] = {572.9f, 572.9f, 572.9f, 572.9f};      /* 180 deg = 1800 us */
static const float q_home[4] = {0, 1.5708f, -1.9199f, -0.5236f};

static volatile uint32_t ticks20;     /* 20 ms frames */
static float q_now[4];

void TIM3_IRQHandler(void) { TIM3->SR = 0; ++ticks20; }

static void servos_write(const float q[4])
{
    volatile uint32_t *ccr = &TIM3->CCR1;
    for (int i = 0; i < 4; ++i) {
        float us = us_zero[i] + q[i] * us_per_rad[i];
        if (us < 500) us = 500;
        if (us > 2500) us = 2500;
        ccr[i] = (uint32_t)us;
        q_now[i] = q[i];
    }
}

static void servos_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;
    TIM3->PSC = 84 - 1;                              /* 1 us */
    TIM3->ARR = 20000 - 1;
    TIM3->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM3->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE | (6u << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    servos_write(q_home);
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    gpio_af(GPIOA, 6, 2); gpio_af(GPIOA, 7, 2); gpio_af(GPIOB, 0, 2); gpio_af(GPIOB, 1, 2);
    NVIC_EnableIRQ(TIM3_IRQn);
}

static void move_joints(const float target[4])       /* blocks until the move is finished */
{
    traj_t t;
    float q[4], start[4];
    memcpy(start, q_now, sizeof start);
    traj_plan(&t, start, target, VMAX, AMAX);
    const uint32_t t0 = ticks20;
    for (int done = 0; !done;) {
        const uint32_t k = ticks20;
        while (ticks20 == k) __WFI();
        done = traj_eval(&t, (float)(ticks20 - t0) * 0.02f, q);
        servos_write(q);
    }
}

static ik_status_t move_to(float x, float y, float z, float pitch_deg)
{
    const pose_t p = {x, y, z, pitch_deg / R2D};
    float q[4];
    const ik_status_t s = arm_ik(&p, q);
    if (s == IK_OK) move_joints(q);
    return s;
}

static char gripper(char cmd)                         /* returns the node's answer, '?' on timeout */
{
    while (USART1->SR & USART_SR_RXNE) (void)USART1->DR;
    while (!(USART1->SR & USART_SR_TXE)) {}
    USART1->DR = (uint8_t)cmd;
    const uint32_t t0 = ticks20;
    while (ticks20 - t0 < 150)                        /* 3 s */
        if (USART1->SR & USART_SR_RXNE) {
            const char c = (char)USART1->DR;
            if (c == 'H' || c == 'E' || c == 'O') return c;
        }
    return '?';
}

static const char *demo(void)
{
    const float *pick = demo_pick, *drop = demo_drop;
    gripper('o');
    if (move_to(pick[0], pick[1], pick[2] + DEMO_LIFT, -90)) return "pick approach not reachable";
    if (move_to(pick[0], pick[1], pick[2], -90)) return "pick not reachable";
    if (gripper('c') != 'H') { move_joints(q_home); return "nothing gripped"; }
    move_to(pick[0], pick[1], pick[2] + DEMO_LIFT, -90);
    if (move_to(drop[0], drop[1], drop[2] + DEMO_LIFT, -90)) return "drop approach not reachable";
    if (move_to(drop[0], drop[1], drop[2], -90)) return "drop not reachable";
    gripper('o');
    move_to(drop[0], drop[1], drop[2] + DEMO_LIFT, -90);
    move_joints(q_home);
    return "done";
}

static void execute(char *s)
{
    char out[64];
    const char *msg = "?";
    if (s[0] == 'g') {
        float v[4];
        char *p = s + 1;
        int n = 0;
        for (; n < 4; ++n) { char *e; v[n] = strtof(p, &e); if (e == p) break; p = e; }
        if (n == 4) {
            const ik_status_t r = move_to(v[0], v[1], v[2], v[3]);
            msg = r == IK_OK ? "ok" : r == IK_LIMIT ? "joint limit" : "out of reach";
        } else msg = "usage: g x y z pitch";
    } else if (s[0] == 'o' || s[0] == 'c') {
        const char r = gripper(s[0]);
        msg = r == 'H' ? "holding" : r == 'E' ? "empty" : r == 'O' ? "open" : "gripper does not answer";
    } else if (s[0] == 'h') { move_joints(q_home); msg = "home"; }
    else if (s[0] == 'd') msg = demo();
    snprintf(out, sizeof out, "%s\r\n", msg);
    uart2_puts(out);
}

int main(void)
{
    char buf[48];
    unsigned n = 0;
    board_clock_init(); cycles_init(); uart2_init(115200);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->APB2ENR;
    gpio_af(GPIOA, 9, 7); gpio_af(GPIOA, 10, 7);
    USART1->BRR = (SYSCLK_HZ + 4800) / 9600;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    servos_init();
    uart2_puts("arm ready\r\n");
    for (;;) {
        if (!(USART2->SR & (USART_SR_RXNE | USART_SR_ORE))) continue;
        const char c = (char)USART2->DR;
        if (c == '\n' || c == '\r') { buf[n] = 0; if (n) execute(buf); n = 0; }
        else if (n < sizeof buf - 1) buf[n++] = c;
    }
}
