#include "service/gyro_debug_service.h"
#include "icm20602/icm20602.h"
#include "common/i2c_bus.h"
#include "task/app_tasks.h"
#include "UART/uart0.h"
#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GYRO_DEBUG_LINE_SIZE       96U
#define GYRO_DEBUG_TEL_PERIOD_MS   200U

static volatile bool g_tel_enabled = true;
static volatile int32_t g_last_base_rpm = 0;
static volatile int32_t g_last_target_deg10 = 0;

static bool parse_arg_i32(int32_t *value)
{
    char *arg = strtok(NULL, " \t");
    if (arg == NULL || value == NULL) {
        return false;
    }
    *value = (int32_t)strtol(arg, NULL, 10);
    return true;
}

static void send_help(void)
{
    uart0_sendStr("GYRO CMD TEL <0|1> | MODE <0|1|2> | RESET | CFG\r\n");
    uart0_sendStr("MODE 0=legacy 1=no_z_accel 2=direct_z_yaw\r\n");
    uart0_sendStr("MOTION CMD BASE <rpm> | YAW <deg> | YAW10 <deg10>\r\n");
    uart0_sendStr("MOTION CMD WHEEL <left_rpm> <right_rpm>\r\n");
    uart0_sendStr("SAFETY CMD STOP | ESTOP | CLR | HELP\r\n");
}

static void send_config(void)
{
    icm20602_diag_t diag = {0};
    char reply[128];
    uint16_t fs_dps = 250U;

    if (icm20602_get_diagnostics(&diag)) {
        fs_dps = diag.full_scale_dps;
    }
    (void)snprintf(reply, sizeof(reply),
                   "GYROCFG mode=%u fs=%u tel=%u estop=%u\r\n",
                   (unsigned int)icm20602_get_filter_mode(),
                   (unsigned int)fs_dps,
                   g_tel_enabled ? 1U : 0U,
                   app_tasks_is_estop_latched() ? 1U : 0U);
    uart0_sendStr(reply);
}

static void reset_stats(void)
{
    icm20602_reset_diagnostics();
    i2c0_async_reset_stats();
    uart0_sendStr("OK RESET\r\n");
}

static void handle_command(char *line)
{
    char *cmd = strtok(line, " \t");
    int32_t value = 0;
    int32_t value2 = 0;

    if (cmd == NULL) {
        return;
    }
    if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
        send_help();
        return;
    }
    if (strcmp(cmd, "CFG") == 0) {
        send_config();
        return;
    }
    if (strcmp(cmd, "RESET") == 0 || strcmp(cmd, "RST") == 0) {
        reset_stats();
        return;
    }
    if (strcmp(cmd, "TEL") == 0) {
        if (!parse_arg_i32(&value)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        g_tel_enabled = (value != 0);
        uart0_sendStr("OK TEL\r\n");
        return;
    }
    if (strcmp(cmd, "MODE") == 0) {
        if (!parse_arg_i32(&value) ||
            !icm20602_set_filter_mode((icm20602_filter_mode_t)value)) {
            uart0_sendStr("ERR MODE\r\n");
            return;
        }
        icm20602_reset_diagnostics();
        i2c0_async_reset_stats();
        uart0_sendStr("OK MODE\r\n");
        return;
    }
    if (strcmp(cmd, "BASE") == 0) {
        if (!parse_arg_i32(&value)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        g_last_base_rpm = value;
        if (app_tasks_set_yaw_target(g_last_base_rpm, g_last_target_deg10)) {
            uart0_sendStr("OK BASE\r\n");
        } else {
            uart0_sendStr("ERR ESTOP\r\n");
        }
        return;
    }
    if (strcmp(cmd, "WHEEL") == 0) {
        if (!parse_arg_i32(&value) || !parse_arg_i32(&value2)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        app_tasks_stop_yaw();
        if (app_tasks_set_wheel_speed_target(value, value2)) {
            uart0_sendStr("OK WHEEL\r\n");
        } else {
            uart0_sendStr("ERR ESTOP\r\n");
        }
        return;
    }
    if (strcmp(cmd, "YAW") == 0 || strcmp(cmd, "YAW10") == 0) {
        if (!parse_arg_i32(&value)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        if (strcmp(cmd, "YAW") == 0) {
            value *= 10;
        }
        g_last_target_deg10 = value;
        if (app_tasks_set_yaw_target(g_last_base_rpm, g_last_target_deg10)) {
            uart0_sendStr("OK YAW\r\n");
        } else {
            uart0_sendStr("ERR ESTOP\r\n");
        }
        return;
    }
    if (strcmp(cmd, "STOP") == 0) {
        app_tasks_stop_yaw();
        g_last_base_rpm = 0;
        g_last_target_deg10 = 0;
        uart0_sendStr("OK STOP\r\n");
        return;
    }
    if (strcmp(cmd, "ESTOP") == 0) {
        app_tasks_estop();
        g_last_base_rpm = 0;
        g_last_target_deg10 = 0;
        uart0_sendStr("EVT ESTOP\r\n");
        return;
    }
    if (strcmp(cmd, "CLR") == 0) {
        app_tasks_clear_estop();
        g_last_base_rpm = 0;
        g_last_target_deg10 = 0;
        uart0_sendStr("OK CLR STOPPED\r\n");
        return;
    }

    uart0_sendStr("ERR CMD\r\n");
}

void gyro_debug_command_task(void *pvParameters)
{
    char line[GYRO_DEBUG_LINE_SIZE];
    uint32_t index = 0U;
    (void)pvParameters;

    send_help();
    send_config();

    for (;;) {
        uint8_t byte = 0U;
        if (!uart0_read_byte(&byte, 100U)) {
            continue;
        }

        if (byte == '\r' || byte == '\n') {
            if (index > 0U) {
                line[index] = '\0';
                handle_command(line);
                index = 0U;
            }
        } else if (index < (sizeof(line) - 1U)) {
            line[index++] = (char)byte;
        } else {
            index = 0U;
            uart0_sendStr("ERR LINE\r\n");
        }
    }
}

void gyro_debug_telemetry_task(void *pvParameters)
{
    uint32_t seq = 0U;
    char line[320];
    (void)pvParameters;

    for (;;) {
        if (g_tel_enabled) {
            icm20602_diag_t diag;
            i2c0_async_stats_t i2c_stats = {0};
            app_attitude_t attitude = {0};

            if (icm20602_get_diagnostics(&diag)) {
                TickType_t ticks = xTaskGetTickCount();
                uint32_t t_ms = (uint32_t)(((uint64_t)ticks * 1000U) /
                                           configTICK_RATE_HZ);
                bool attitude_ok = app_tasks_get_attitude(&attitude) &&
                                   attitude.valid;
                (void)i2c0_async_get_stats(&i2c_stats);

                (void)snprintf(line, sizeof(line),
                    "IMU seq=%lu t=%lu mode=%u fs=%u still=%u rawz=%d maxz=%u "
                    "clip=%lu gz=%ld fgz=%ld bias=%ld temp=%d dt=%lu/%lu bad=%lu "
                    "acc=%u hez=%ld ifbz=%ld ga=%ld ma=%ld sy=%ld ay=%ld "
                    "i2c=%lu/%lu/%lu/%lu estop=%u\r\n",
                    (unsigned long)seq++, (unsigned long)t_ms,
                    (unsigned int)diag.filter_mode,
                    (unsigned int)diag.full_scale_dps,
                    diag.still ? 1U : 0U,
                    (int)diag.raw_gyr_z,
                    (unsigned int)diag.max_abs_raw_gyr_z,
                    (unsigned long)diag.saturation_count,
                    (long)diag.corrected_gz_mdps,
                    (long)diag.feedback_gz_mdps,
                    (long)diag.gyro_zero_z_milli_lsb,
                    (int)diag.raw_temp,
                    (unsigned long)diag.dt_measured_us,
                    (unsigned long)diag.dt_used_us,
                    (unsigned long)diag.dt_fallback_count,
                    (unsigned int)diag.accel_norm_mg,
                    (long)diag.halfez_u6,
                    (long)diag.integral_fbz_urad_s,
                    (long)diag.raw_gyro_angle_deg10,
                    (long)diag.mahony_angle_deg10,
                    (long)diag.sensor_yaw_deg10,
                    attitude_ok ? (long)attitude.yaw_deg10 : 0L,
                    (unsigned long)i2c_stats.complete_count,
                    (unsigned long)i2c_stats.start_reject_count,
                    (unsigned long)i2c_stats.error_count,
                    (unsigned long)i2c_stats.short_read_count,
                    app_tasks_is_estop_latched() ? 1U : 0U);
                uart0_sendStr(line);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(GYRO_DEBUG_TEL_PERIOD_MS));
    }
}
