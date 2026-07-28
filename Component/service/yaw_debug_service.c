#include "service/yaw_debug_service.h"
#include "service/yaw_loop_service.h"
#include "service/speed_service.h"
#include "task/app_tasks.h"
#include "UART/uart0.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define YAW_DEBUG_LINE_SIZE 128U
#define YAW_DEBUG_TEL_PERIOD_MS 200U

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

static bool apply_config(const yaw_control_config_t *config, const char *name)
{
    if (!yaw_loop_service_set_config(config)) {
        uart0_sendStr("ERR CONFIG\r\n");
        return false;
    }

    char reply[40];
    (void)snprintf(reply, sizeof(reply), "OK %s\r\n", name);
    uart0_sendStr(reply);
    return true;
}

static void send_help(void)
{
    uart0_sendStr("CMD BASE <rpm> | YAW <deg> | YAW10 <deg10>\r\n");
    uart0_sendStr("CMD PIDY <kp> <ki> <kd> | OUTY <rpm>\r\n");
    uart0_sendStr("CMD MINY <rpm> | DBY <d10> | REY <d10> <count>\r\n");
    uart0_sendStr("CMD IZONEY <d10> | ILIMY <rpm> | ZONEY <d10>\r\n");
    uart0_sendStr("CMD RAMPY <d10/50ms> | RECY <rpm> | FFS <pwm>\r\n");
    uart0_sendStr("CMD CAPY <base_rpm> <err_div> | ABY <0|1> [zone derr]\r\n");
    uart0_sendStr("CMD START | STOP | ESTOP | CLR | TEL <0|1> | CFG | HELP\r\n");
}

static void send_config(void)
{
    yaw_control_config_t cfg;
    char buf[320];

    if (!yaw_loop_service_get_config(&cfg)) {
        uart0_sendStr("ERR CONFIG\r\n");
        return;
    }

    (void)snprintf(buf, sizeof(buf),
        "CFG kp=%ld ki=%ld kd=%ld out=%ld min=%ld db=%ld re=%ld rc=%u "
        "iz=%ld il=%ld zone=%ld rec=%ld ramp=%ld capb=%ld capd=%ld "
        "aby=%d abz=%ld abd=%ld ffs=%ld\r\n",
        (long)cfg.kp_milli, (long)cfg.ki_milli, (long)cfg.kd_milli,
        (long)cfg.output_limit_rpm, (long)cfg.min_turn_rpm,
        (long)cfg.deadband_deg10, (long)cfg.reacquire_deg10,
        (unsigned int)cfg.reacquire_confirm_count,
        (long)cfg.integral_zone_deg10, (long)cfg.integral_limit_rpm,
        (long)cfg.min_turn_zone_deg10, (long)cfg.recover_max_turn_rpm,
        (long)cfg.target_ramp_step_deg10, (long)cfg.dynamic_cap_base_rpm,
        (long)cfg.dynamic_cap_err_div, cfg.approach_brake_enable ? 1 : 0,
        (long)cfg.approach_brake_zone_deg10,
        (long)cfg.approach_derr_deg10,
        (long)speed_service_get_start_ff_pwm());
    uart0_sendStr(buf);
}

static void handle_command(char *line)
{
    char *cmd = strtok(line, " \t");
    int32_t a = 0;
    int32_t b = 0;
    int32_t c = 0;
    yaw_control_config_t cfg;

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
    if (strcmp(cmd, "TEL") == 0) {
        if (!parse_arg_i32(&a)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        g_tel_enabled = (a != 0);
        uart0_sendStr("OK TEL\r\n");
        return;
    }
    if (strcmp(cmd, "BASE") == 0 || strcmp(cmd, "SPD") == 0) {
        if (!parse_arg_i32(&a)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        g_last_base_rpm = a;
        if (app_tasks_set_yaw_target(a, g_last_target_deg10)) {
            uart0_sendStr("OK BASE\r\n");
        } else {
            uart0_sendStr("ERR ESTOP\r\n");
        }
        return;
    }
    if (strcmp(cmd, "YAW") == 0 || strcmp(cmd, "YAW10") == 0) {
        if (!parse_arg_i32(&a)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        if (strcmp(cmd, "YAW") == 0) {
            a *= 10;
        }
        g_last_target_deg10 = yaw_normalize_deg10(a);
        if (app_tasks_set_yaw_target(g_last_base_rpm, g_last_target_deg10)) {
            uart0_sendStr("OK YAW\r\n");
        } else {
            uart0_sendStr("ERR ESTOP\r\n");
        }
        return;
    }
    if (strcmp(cmd, "START") == 0) {
        app_tasks_clear_estop();
        if (app_tasks_set_yaw_target(g_last_base_rpm, g_last_target_deg10)) {
            uart0_sendStr("OK START\r\n");
        } else {
            uart0_sendStr("ERR START\r\n");
        }
        return;
    }
    if (strcmp(cmd, "STOP") == 0) {
        app_tasks_stop_yaw();
        uart0_sendStr("OK STOP\r\n");
        return;
    }
    if (strcmp(cmd, "ESTOP") == 0) {
        app_tasks_estop();
        uart0_sendStr("EVT ESTOP\r\n");
        return;
    }
    if (strcmp(cmd, "CLR") == 0) {
        app_tasks_clear_estop();
        uart0_sendStr("OK CLR\r\n");
        return;
    }

    if (!yaw_loop_service_get_config(&cfg)) {
        uart0_sendStr("ERR CONFIG\r\n");
        return;
    }

    if (strcmp(cmd, "PIDY") == 0) {
        if (!parse_arg_i32(&a) || !parse_arg_i32(&b) ||
            !parse_arg_i32(&c)) {
            uart0_sendStr("ERR ARG\r\n");
            return;
        }
        cfg.kp_milli = a;
        cfg.ki_milli = b;
        cfg.kd_milli = c;
        (void)apply_config(&cfg, "PIDY");
        return;
    }
    if (strcmp(cmd, "OUTY") == 0 && parse_arg_i32(&a)) {
        cfg.output_limit_rpm = a;
        (void)apply_config(&cfg, "OUTY");
        return;
    }
    if (strcmp(cmd, "MINY") == 0 && parse_arg_i32(&a)) {
        cfg.min_turn_rpm = a;
        (void)apply_config(&cfg, "MINY");
        return;
    }
    if (strcmp(cmd, "DBY") == 0 && parse_arg_i32(&a)) {
        cfg.deadband_deg10 = a;
        (void)apply_config(&cfg, "DBY");
        return;
    }
    if (strcmp(cmd, "REY") == 0 && parse_arg_i32(&a) &&
        parse_arg_i32(&b)) {
        cfg.reacquire_deg10 = a;
        cfg.reacquire_confirm_count = (uint8_t)b;
        (void)apply_config(&cfg, "REY");
        return;
    }
    if (strcmp(cmd, "IZONEY") == 0 && parse_arg_i32(&a)) {
        cfg.integral_zone_deg10 = a;
        (void)apply_config(&cfg, "IZONEY");
        return;
    }
    if (strcmp(cmd, "ILIMY") == 0 && parse_arg_i32(&a)) {
        cfg.integral_limit_rpm = a;
        (void)apply_config(&cfg, "ILIMY");
        return;
    }
    if (strcmp(cmd, "ZONEY") == 0 && parse_arg_i32(&a)) {
        cfg.min_turn_zone_deg10 = a;
        (void)apply_config(&cfg, "ZONEY");
        return;
    }
    if (strcmp(cmd, "RECY") == 0 && parse_arg_i32(&a)) {
        cfg.recover_max_turn_rpm = a;
        (void)apply_config(&cfg, "RECY");
        return;
    }
    if (strcmp(cmd, "RAMPY") == 0 && parse_arg_i32(&a)) {
        cfg.target_ramp_step_deg10 = a;
        (void)apply_config(&cfg, "RAMPY");
        return;
    }
    if (strcmp(cmd, "CAPY") == 0 && parse_arg_i32(&a) &&
        parse_arg_i32(&b)) {
        cfg.dynamic_cap_base_rpm = a;
        cfg.dynamic_cap_err_div = b;
        (void)apply_config(&cfg, "CAPY");
        return;
    }
    if (strcmp(cmd, "ABY") == 0 && parse_arg_i32(&a)) {
        cfg.approach_brake_enable = (a != 0);
        if (parse_arg_i32(&b)) {
            cfg.approach_brake_zone_deg10 = b;
            if (parse_arg_i32(&c)) {
                cfg.approach_derr_deg10 = c;
            }
        }
        (void)apply_config(&cfg, "ABY");
        return;
    }
    if (strcmp(cmd, "FFS") == 0 && parse_arg_i32(&a)) {
        speed_service_set_start_ff_pwm(a);
        uart0_sendStr("OK FFS\r\n");
        return;
    }

    uart0_sendStr("ERR ARG_OR_CMD\r\n");
}

void yaw_debug_command_task(void *pvParameters)
{
    char line[YAW_DEBUG_LINE_SIZE];
    uint32_t index = 0;
    (void)pvParameters;

    send_help();
    send_config();

    for (;;) {
        uint8_t byte = 0;
        if (!uart0_read_byte(&byte, 100U)) {
            continue;
        }

        if (byte == '\r' || byte == '\n') {
            if (index > 0U) {
                line[index] = '\0';
                handle_command(line);
                index = 0;
            }
        } else if (index < (sizeof(line) - 1U)) {
            line[index++] = (char)byte;
        } else {
            index = 0;
            uart0_sendStr("ERR LINE_TOO_LONG\r\n");
        }
    }
}

void yaw_debug_telemetry_task(void *pvParameters)
{
    uint32_t seq = 0;
    char buf[176];
    (void)pvParameters;

    for (;;) {
        app_vehicle_state_t state;

        if (g_tel_enabled && app_tasks_get_vehicle_state(&state) &&
            state.yaw_status_available && state.wheel_speed_available) {
            const app_yaw_status_t *yaw = &state.yaw;
            const app_wheel_speed_t *wheel = &state.wheel_speed;
            TickType_t ticks = xTaskGetTickCount();
            uint32_t t_ms = (uint32_t)(((uint64_t)ticks * 1000U) /
                                       configTICK_RATE_HZ);

            if (yaw->enabled) {
                g_last_base_rpm = yaw->base_speed_rpm;
                g_last_target_deg10 = yaw->target_yaw_deg10;
            }

            /* 无线串口对长 key-value 行会丢字节，因此使用单行定长字段：
             * T,seq,t,estop,en,att,tgt,ct,yaw,err,ce,derr,boost,abrk,st,
             * cap,turn,wl,wr,ls,rs,l,r,lp,rp,ff,seq2。首尾序号必须一致。 */
            uint32_t frame_seq = seq++;
            (void)snprintf(buf, sizeof(buf),
                "T,%lu,%lu,%d,%d,%d,%ld,%ld,%ld,%ld,%ld,%ld,%d,%d,%d,"
                "%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d,%lu\r\n",
                (unsigned long)frame_seq, (unsigned long)t_ms,
                yaw->estop_latched ? 1 : 0, yaw->enabled ? 1 : 0,
                (state.attitude_available && state.attitude.valid) ? 1 : 0,
                (long)yaw->target_yaw_deg10,
                (long)yaw->control_target_deg10,
                (long)yaw->current_yaw_deg10,
                (long)yaw->error_yaw_deg10,
                (long)yaw->control_error_deg10,
                (long)yaw->derr_deg10,
                yaw->static_boost_active ? 1 : 0,
                yaw->approaching_close ? 1 : 0,
                yaw->settled ? 1 : 0,
                (long)yaw->dynamic_limit_rpm,
                (long)yaw->turn_rpm,
                (long)wheel->left_target_rpm,
                (long)wheel->right_target_rpm,
                (long)wheel->left_setpoint_rpm,
                (long)wheel->right_setpoint_rpm,
                (long)wheel->left_rpm,
                (long)wheel->right_rpm,
                (long)wheel->left_pwm,
                (long)wheel->right_pwm,
                wheel->low_speed_ff_enable ? 1 : 0,
                (unsigned long)frame_seq);
            uart0_sendStr(buf);
        }

        vTaskDelay(pdMS_TO_TICKS(YAW_DEBUG_TEL_PERIOD_MS));
    }
}
