/* Speed control of a DC gearmotor under FreeRTOS.
 *
 *   encoder task   1 kHz  prio 4   counts -> filtered speed, mailbox queue
 *   control task   200 Hz prio 3   PI + feedforward -> PWM
 *   command task   event  prio 2   "s<rpm>\n" from the UART receive interrupt
 *   telemetry task 20 Hz  prio 1   CSV over UART, allowed to be late
 */
#include "FreeRTOS.h"
#include "board.h"
#include "motor_hw.h"
#include "pid.h"
#include "queue.h"
#include "task.h"
#include <stdio.h>
#include <stdlib.h>

#define RPM_TO_RADS 0.104719755f
#define SPEED_WINDOW 10                 /* ms, encoder difference window */

typedef struct { float ref, speed, volts; } telemetry_t;

static QueueHandle_t q_speed, q_ref, q_telem, q_rx;
static volatile uint32_t late_cycles, worst_exec_cyc;   /* missed control periods, longest step */

static void encoder_task(void *arg)
{
    (void)arg;
    int16_t hist[SPEED_WINDOW] = {0};
    unsigned k = 0;
    float speed = 0;
    TickType_t wake = xTaskGetTickCount();
    const float scale = 6.2831853f / COUNTS_PER_REV / (SPEED_WINDOW * 1e-3f);
    const int16_t c0 = motor_encoder_count();
    for (unsigned i = 0; i < SPEED_WINDOW; ++i) hist[i] = c0;
    for (;;) {
#ifdef SIM
        motor_sim_step(1e-3f);
#endif
        const int16_t now = motor_encoder_count();
        const int16_t diff = (int16_t)((uint16_t)now - (uint16_t)hist[k]);  /* safe across wrap */
        hist[k] = now;
        k = (k + 1) % SPEED_WINDOW;
        speed += 0.2f * (diff * scale - speed);
        xQueueOverwrite(q_speed, &speed);
        xTaskDelayUntil(&wake, 1);
    }
}

static void control_task(void *arg)
{
    (void)arg;
    /* Lambda tuning from the identified model: K = 2.86 rad/s/V, tau = 50 ms, closed loop 60 ms */
    const pid_config_t cfg = {.kp = 0.29f, .ki = 5.8f, .kd = 0, .dt = 5e-3f, .tau_d = 0, .kaw = 20.0f,
                              .out_min = -SUPPLY_V, .out_max = SUPPLY_V};
    pid_ctrl_t pid;
    float ref = 0, speed = 0;
    pid_init(&pid, &cfg);
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        const uint32_t t0 = cycles_now();
        xQueuePeek(q_ref, &ref, 0);
        xQueuePeek(q_speed, &speed, 0);
        const float u = pid_update(&pid, ref, speed, 0.0f);
        motor_set_voltage(u);
        const telemetry_t t = {ref, speed, u};
        xQueueOverwrite(q_telem, &t);
        const uint32_t dur = cycles_now() - t0;
        if (dur > worst_exec_cyc) worst_exec_cyc = dur;
        if (xTaskDelayUntil(&wake, 5) == pdFALSE) ++late_cycles;
    }
}

void USART2_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    if (USART2->SR & (USART_SR_RXNE | USART_SR_ORE)) {
        const char c = (char)USART2->DR;
        xQueueSendFromISR(q_rx, &c, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

static void command_task(void *arg)
{
    (void)arg;
    char buf[12], c;
    unsigned n = 0;
    for (;;) {
        xQueueReceive(q_rx, &c, portMAX_DELAY);
        if (c == '\n' || c == '\r') {
            buf[n] = 0;
            if (n > 1 && buf[0] == 's') {
                long rpm = strtol(buf + 1, 0, 10);
                if (rpm > 300) rpm = 300;
                if (rpm < -300) rpm = -300;
                const float ref = (float)rpm * RPM_TO_RADS;
                xQueueOverwrite(q_ref, &ref);
            }
            n = 0;
        } else if (n < sizeof buf - 1) buf[n++] = c;
    }
}

static void telemetry_task(void *arg)
{
    (void)arg;
    char line[80];
    TickType_t wake = xTaskGetTickCount();
    uart2_puts("t_ms,ref_mrad_s,speed_mrad_s,volt_mV,late,worst_us\r\n");
    for (;;) {
        telemetry_t t;
        if (xQueuePeek(q_telem, &t, 0)) {
            snprintf(line, sizeof line, "%lu,%d,%d,%d,%lu,%lu\r\n", (unsigned long)xTaskGetTickCount(),
                     (int)(t.ref * 1000), (int)(t.speed * 1000), (int)(t.volts * 1000),
                     (unsigned long)late_cycles, (unsigned long)(worst_exec_cyc / (SYSCLK_HZ / 1000000u)));
            uart2_puts(line);
        }
        xTaskDelayUntil(&wake, TELEMETRY_MS);
    }
}

#ifdef SIM
/* Scripted test: step, load torque, reversal */
static void scenario_task(void *arg)
{
    (void)arg;
    float ref;
    vTaskDelay(200);  ref = 150 * RPM_TO_RADS;  xQueueOverwrite(q_ref, &ref);
    vTaskDelay(1000); motor_sim_load(0.25f);
    vTaskDelay(800);  motor_sim_load(0);
    vTaskDelay(500);  ref = -100 * RPM_TO_RADS; xQueueOverwrite(q_ref, &ref);
    for (;;) vTaskDelay(1000);
}
#endif

void vApplicationStackOverflowHook(TaskHandle_t t, char *name) { (void)t; (void)name; motor_set_voltage(0); for (;;) {} }
void vApplicationMallocFailedHook(void) { for (;;) {} }

int main(void)
{
    board_clock_init();
    cycles_init();
    uart2_init(115200);
    motor_init();
    motor_set_voltage(0);

    q_speed = xQueueCreate(1, sizeof(float));
    q_ref   = xQueueCreate(1, sizeof(float));
    q_telem = xQueueCreate(1, sizeof(telemetry_t));
    q_rx    = xQueueCreate(16, 1);
    xTaskCreate(encoder_task, "encoder", 192, 0, 4, 0);
    xTaskCreate(control_task, "control", 256, 0, 3, 0);
    xTaskCreate(command_task, "command", 192, 0, 2, 0);
    xTaskCreate(telemetry_task, "telem", 384, 0, 1, 0);
#ifdef SIM
    xTaskCreate(scenario_task, "scenario", 128, 0, 2, 0);
#endif
    USART2->CR1 |= USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 6);       /* must be numerically >= the FreeRTOS syscall limit (5) */
    NVIC_EnableIRQ(USART2_IRQn);
    vTaskStartScheduler();
    for (;;) {}
}
