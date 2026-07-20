#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "task/app_tasks.h"
#include "gray_sensor/gray_sensor.h"
#include "led/key.h"
#include "led/led.h"
#include "oled/oled.h"
#include "UART/uart0.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CALIBRATION_FRAME_COUNT 200U
#define CALIBRATION_OLED_PERIOD_MS 100U

typedef enum {
    CAL_STATE_WAIT_WHITE = 0,
    CAL_STATE_CAPTURE_WHITE,
    CAL_STATE_WAIT_BLACK,
    CAL_STATE_CAPTURE_BLACK,
    CAL_STATE_DONE,
    CAL_STATE_ERROR
} calibration_state_t;

typedef struct {
    calibration_state_t state;
    uint16_t sample_count;
    uint8_t valid_mask;
    bool adc_ok;
    uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t white_avg[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t white_min[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t white_max[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t black_avg[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t black_min[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t black_max[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t white_strength_max[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t black_strength_min[GRAY_SENSOR_CHANNEL_COUNT];
} calibration_snapshot_t;

typedef struct {
    uint32_t sum[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t min[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t max[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t count;
} calibration_accumulator_t;

static TaskHandle_t g_calibration_task_handle = NULL;
static QueueHandle_t g_calibration_snapshot_queue = NULL;

static void accumulator_reset(calibration_accumulator_t *acc)
{
    uint8_t channel;
    memset(acc, 0, sizeof(*acc));
    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        acc->min[channel] = UINT16_MAX;
    }
}

static void accumulator_add(calibration_accumulator_t *acc,
                            const uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT])
{
    uint8_t channel;
    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        uint16_t value = raw[channel];
        acc->sum[channel] += value;
        if (value < acc->min[channel]) {
            acc->min[channel] = value;
        }
        if (value > acc->max[channel]) {
            acc->max[channel] = value;
        }
    }
    acc->count++;
}

static void accumulator_finish(const calibration_accumulator_t *acc,
                               uint16_t avg[GRAY_SENSOR_CHANNEL_COUNT],
                               uint16_t min[GRAY_SENSOR_CHANNEL_COUNT],
                               uint16_t max[GRAY_SENSOR_CHANNEL_COUNT])
{
    uint8_t channel;
    if (acc->count == 0U) {
        return;
    }
    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        avg[channel] = (uint16_t)(acc->sum[channel] / acc->count);
        min[channel] = acc->min[channel];
        max[channel] = acc->max[channel];
    }
}

static uint16_t calibration_strength(uint16_t raw,
                                     uint16_t white,
                                     uint16_t black)
{
    if (white <= black) {
        return 0U;
    }
    if (raw <= black) {
        return GRAY_SENSOR_ADC_FULL_SCALE;
    }
    if (raw >= white) {
        return 0U;
    }

    uint32_t normalized = ((uint32_t)(raw - black) *
                           GRAY_SENSOR_ADC_FULL_SCALE) /
                          ((uint32_t)white - black);
    return (uint16_t)(GRAY_SENSOR_ADC_FULL_SCALE - normalized);
}

static uint8_t validate_calibration(calibration_snapshot_t *snapshot)
{
    uint8_t channel;
    uint8_t mask = 0U;
    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        uint16_t white = snapshot->white_avg[channel];
        uint16_t black = snapshot->black_avg[channel];
        bool span_ok = white > black &&
            (uint16_t)(white - black) >= GRAY_SENSOR_MIN_CALIBRATION_SPAN;

        if (!span_ok) {
            snapshot->white_strength_max[channel] =
                GRAY_SENSOR_ADC_FULL_SCALE;
            snapshot->black_strength_min[channel] = 0U;
            continue;
        }

        /* WHITE_MIN 是最暗白底，强度最大；BLACK_MAX 是最亮黑底，
         * 强度最小。二者都越过同一阈值，才保证新循迹判线有余量。 */
        snapshot->white_strength_max[channel] = calibration_strength(
            snapshot->white_min[channel], white, black);
        snapshot->black_strength_min[channel] = calibration_strength(
            snapshot->black_max[channel], white, black);

        if (snapshot->white_strength_max[channel] <
                GRAY_SENSOR_LINE_STRONG_MIN &&
            snapshot->black_strength_min[channel] >=
                GRAY_SENSOR_LINE_STRONG_MIN) {
            mask |= (uint8_t)(1U << channel);
        }
    }
    return mask;
}

static void publish_snapshot(const calibration_snapshot_t *snapshot)
{
    if (g_calibration_snapshot_queue != NULL) {
        (void)xQueueOverwrite(g_calibration_snapshot_queue, snapshot);
    }
}

static const char *state_name(calibration_state_t state)
{
    switch (state) {
    case CAL_STATE_WAIT_WHITE:    return "WAIT WHITE";
    case CAL_STATE_CAPTURE_WHITE: return "CAP WHITE";
    case CAL_STATE_WAIT_BLACK:    return "WAIT BLACK";
    case CAL_STATE_CAPTURE_BLACK: return "CAP BLACK";
    case CAL_STATE_DONE:          return "CAL DONE";
    case CAL_STATE_ERROR:         return "CAL ERROR";
    default:                      return "UNKNOWN";
    }
}

static void led_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void calibration_task(void *pvParameters)
{
    (void)pvParameters;
    calibration_snapshot_t snapshot = {0};
    calibration_accumulator_t accumulator;
    bool key_was = false;

    snapshot.state = CAL_STATE_WAIT_WHITE;
    snapshot.adc_ok = true;
    accumulator_reset(&accumulator);
    publish_snapshot(&snapshot);

    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        bool scan_ok = gray_sensor_scan_raw(snapshot.raw);
        snapshot.adc_ok = scan_ok;
        bool key_now = key_read_user();
        bool key_pressed = key_now && !key_was;
        key_was = key_now;

        if (!scan_ok) {
            snapshot.state = CAL_STATE_ERROR;
            snapshot.sample_count = 0U;
            snapshot.valid_mask = 0U;
            publish_snapshot(&snapshot);
            continue;
        }

        switch (snapshot.state) {
        case CAL_STATE_WAIT_WHITE:
            if (key_pressed) {
                accumulator_reset(&accumulator);
                snapshot.sample_count = 0U;
                snapshot.state = CAL_STATE_CAPTURE_WHITE;
            }
            break;

        case CAL_STATE_CAPTURE_WHITE:
            accumulator_add(&accumulator, snapshot.raw);
            snapshot.sample_count = accumulator.count;
            if (accumulator.count >= CALIBRATION_FRAME_COUNT) {
                accumulator_finish(&accumulator,
                                   snapshot.white_avg,
                                   snapshot.white_min,
                                   snapshot.white_max);
                snapshot.sample_count = 0U;
                snapshot.state = CAL_STATE_WAIT_BLACK;
            }
            break;

        case CAL_STATE_WAIT_BLACK:
            if (key_pressed) {
                accumulator_reset(&accumulator);
                snapshot.sample_count = 0U;
                snapshot.state = CAL_STATE_CAPTURE_BLACK;
            }
            break;

        case CAL_STATE_CAPTURE_BLACK:
            accumulator_add(&accumulator, snapshot.raw);
            snapshot.sample_count = accumulator.count;
            if (accumulator.count >= CALIBRATION_FRAME_COUNT) {
                accumulator_finish(&accumulator,
                                   snapshot.black_avg,
                                   snapshot.black_min,
                                   snapshot.black_max);
                snapshot.valid_mask = validate_calibration(&snapshot);
                snapshot.sample_count = 0U;
                snapshot.state = (snapshot.valid_mask == 0xFFU) ?
                                 CAL_STATE_DONE : CAL_STATE_ERROR;
            }
            break;

        case CAL_STATE_DONE:
        case CAL_STATE_ERROR:
            if (key_pressed) {
                calibration_snapshot_t restart = {0};
                restart.state = CAL_STATE_WAIT_WHITE;
                restart.adc_ok = true;
                snapshot = restart;
                accumulator_reset(&accumulator);
            }
            break;

        default:
            snapshot.state = CAL_STATE_ERROR;
            break;
        }

        publish_snapshot(&snapshot);
    }
}

static void oled_show_values(const char *title,
                             const uint16_t values[GRAY_SENSOR_CHANNEL_COUNT])
{
    OLED_vsprint(0, 0, 12, "%s", title);
    OLED_vsprint(0, 12, 12, "1:%4u 2:%4u", values[0], values[1]);
    OLED_vsprint(0, 24, 12, "3:%4u 4:%4u", values[2], values[3]);
    OLED_vsprint(0, 36, 12, "5:%4u 6:%4u", values[4], values[5]);
    OLED_vsprint(0, 48, 12, "7:%4u 8:%4u", values[6], values[7]);
}

static void oled_task(void *pvParameters)
{
    (void)pvParameters;
    calibration_snapshot_t snapshot = {0};
    uint8_t done_page = 0U;
    uint8_t page_ticks = 0U;

    OLED_Init();
    OLED_Clear();
    OLED_vsprint(0, 0, 16, "Gray Cal Init");
    OLED_Refresh();

    for (;;) {
        if (g_calibration_snapshot_queue != NULL &&
            xQueuePeek(g_calibration_snapshot_queue, &snapshot, 0) == pdPASS) {
            OLED_Clear();
            if (snapshot.state == CAL_STATE_CAPTURE_WHITE ||
                snapshot.state == CAL_STATE_CAPTURE_BLACK) {
                OLED_vsprint(0, 0, 12, "%s %3u/200",
                             state_name(snapshot.state), snapshot.sample_count);
                OLED_vsprint(0, 12, 12, "1:%4u 2:%4u", snapshot.raw[0], snapshot.raw[1]);
                OLED_vsprint(0, 24, 12, "3:%4u 4:%4u", snapshot.raw[2], snapshot.raw[3]);
                OLED_vsprint(0, 36, 12, "5:%4u 6:%4u", snapshot.raw[4], snapshot.raw[5]);
                OLED_vsprint(0, 48, 12, "7:%4u 8:%4u", snapshot.raw[6], snapshot.raw[7]);
            } else if (snapshot.state == CAL_STATE_WAIT_BLACK) {
                oled_show_values("WHITE DONE/PB21", snapshot.white_avg);
            } else if (snapshot.state == CAL_STATE_DONE) {
                if (done_page == 0U) {
                    oled_show_values("DONE WHITE", snapshot.white_avg);
                } else {
                    oled_show_values("DONE BLACK", snapshot.black_avg);
                }
            } else if (snapshot.state == CAL_STATE_ERROR) {
                OLED_vsprint(0, 0, 12, "CAL ERROR PB21");
                OLED_vsprint(0, 12, 12, "ADC:%s MASK:%02X",
                             snapshot.adc_ok ? "OK" : "FAIL",
                             snapshot.valid_mask);
                OLED_vsprint(0, 24, 12, "Check span/level");
                OLED_vsprint(0, 36, 12, "Wstr < %u", GRAY_SENSOR_LINE_STRONG_MIN);
                OLED_vsprint(0, 48, 12, "Bstr >= %u", GRAY_SENSOR_LINE_STRONG_MIN);
            } else {
                OLED_vsprint(0, 0, 12, "WAIT WHITE");
                OLED_vsprint(0, 12, 12, "Place all white");
                OLED_vsprint(0, 24, 12, "Press PB21");
                OLED_vsprint(0, 36, 12, "OUT:PB25 A0_4");
                OLED_vsprint(0, 48, 12, "Motor disabled");
            }
            OLED_Refresh();

            page_ticks++;
            if (page_ticks >= 10U) {
                page_ticks = 0U;
                done_page ^= 1U;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(CALIBRATION_OLED_PERIOD_MS));
    }
}

static void uart_print_array(const char *name,
                             const uint16_t values[GRAY_SENSOR_CHANNEL_COUNT])
{
    char buffer[192];
    snprintf(buffer, sizeof(buffer),
             "%s,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
             name, values[0], values[1], values[2], values[3],
             values[4], values[5], values[6], values[7]);
    uart0_sendStr(buffer);
}

static void uart_print_quality(const calibration_snapshot_t *snapshot)
{
    char buffer[128];
    snprintf(buffer, sizeof(buffer),
             "QUALITY strong_threshold=%u valid_mask=%02X\r\n",
             GRAY_SENSOR_LINE_STRONG_MIN, snapshot->valid_mask);
    uart0_sendStr(buffer);

    for (uint8_t channel = 0U;
         channel < GRAY_SENSOR_CHANNEL_COUNT;
         channel++) {
        uint16_t span = (snapshot->white_avg[channel] >
                         snapshot->black_avg[channel]) ?
            (uint16_t)(snapshot->white_avg[channel] -
                       snapshot->black_avg[channel]) : 0U;
        uint8_t pass = (snapshot->valid_mask &
                        (uint8_t)(1U << channel)) ? 1U : 0U;
        snprintf(buffer, sizeof(buffer),
                 "QUALITY ch=%u span=%u wstr_max=%u bstr_min=%u pass=%u\r\n",
                 (unsigned int)(channel + 1U), span,
                 snapshot->white_strength_max[channel],
                 snapshot->black_strength_min[channel], pass);
        uart0_sendStr(buffer);
    }
}

static void uart_print_config_macros(const calibration_snapshot_t *snapshot)
{
    char buffer[256];
    snprintf(buffer, sizeof(buffer),
             "#define GRAY_SENSOR_WHITE_VALUES \\\r\n"
             "    {%uU,%uU,%uU,%uU,%uU,%uU,%uU,%uU}\r\n",
             snapshot->white_avg[0], snapshot->white_avg[1],
             snapshot->white_avg[2], snapshot->white_avg[3],
             snapshot->white_avg[4], snapshot->white_avg[5],
             snapshot->white_avg[6], snapshot->white_avg[7]);
    uart0_sendStr(buffer);
    snprintf(buffer, sizeof(buffer),
             "#define GRAY_SENSOR_BLACK_VALUES \\\r\n"
             "    {%uU,%uU,%uU,%uU,%uU,%uU,%uU,%uU}\r\n"
             "#define GRAY_SENSOR_CALIBRATION_READY 1\r\n",
             snapshot->black_avg[0], snapshot->black_avg[1],
             snapshot->black_avg[2], snapshot->black_avg[3],
             snapshot->black_avg[4], snapshot->black_avg[5],
             snapshot->black_avg[6], snapshot->black_avg[7]);
    uart0_sendStr(buffer);
}

static void uart_result_task(void *pvParameters)
{
    (void)pvParameters;
    calibration_snapshot_t snapshot = {0};
    calibration_state_t last_state = (calibration_state_t)0xFF;
    char buffer[256];

    for (;;) {
        if (g_calibration_snapshot_queue != NULL &&
            xQueuePeek(g_calibration_snapshot_queue, &snapshot, 0) == pdPASS &&
            snapshot.state != last_state) {
            snprintf(buffer, sizeof(buffer), "CAL state=%s count=%u mask=%02X adc=%u\r\n",
                     state_name(snapshot.state), snapshot.sample_count,
                     snapshot.valid_mask, snapshot.adc_ok ? 1U : 0U);
            uart0_sendStr(buffer);

            if (snapshot.state == CAL_STATE_WAIT_BLACK) {
                uart_print_array("WHITE_AVG", snapshot.white_avg);
                uart_print_array("WHITE_MIN", snapshot.white_min);
                uart_print_array("WHITE_MAX", snapshot.white_max);
            } else if (snapshot.state == CAL_STATE_DONE ||
                       snapshot.state == CAL_STATE_ERROR) {
                uart_print_array("WHITE_AVG", snapshot.white_avg);
                uart_print_array("WHITE_MIN", snapshot.white_min);
                uart_print_array("WHITE_MAX", snapshot.white_max);
                uart_print_array("BLACK_AVG", snapshot.black_avg);
                uart_print_array("BLACK_MIN", snapshot.black_min);
                uart_print_array("BLACK_MAX", snapshot.black_max);
                uart_print_quality(&snapshot);
                if (snapshot.state == CAL_STATE_DONE) {
                    uart_print_config_macros(&snapshot);
                } else {
                    uart0_sendStr("CONFIG_NOT_READY calibration quality failed\r\n");
                }
            }
            last_state = snapshot.state;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void app_tasks_start(void)
{
    g_calibration_snapshot_queue =
        xQueueCreate(1, sizeof(calibration_snapshot_t));
    if (g_calibration_snapshot_queue == NULL) {
        while (1) {}
    }

    xTaskCreate(calibration_task, "GRAY_CAL", 512, NULL, 4,
                &g_calibration_task_handle);
    xTaskCreate(oled_task, "OLED", 512, NULL, 1, NULL);
    xTaskCreate(uart_result_task, "CAL_UART", 512, NULL, 1, NULL);
    xTaskCreate(led_task, "LED", 128, NULL, 1, NULL);

    vTaskStartScheduler();
    while (1) {}
}

void TIMER_0_INST_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (DL_TimerG_getPendingInterrupt(TIMER_0_INST) == DL_TIMER_IIDX_ZERO &&
        g_calibration_task_handle != NULL) {
        vTaskNotifyGiveFromISR(g_calibration_task_handle,
                               &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    while (1) {}
}

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
    static StaticTask_t xIdleTaskTCB;
    static StackType_t uxIdleTaskStack[configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
{
    static StaticTask_t xTimerTaskTCB;
    static StackType_t uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
