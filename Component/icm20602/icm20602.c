/**
 * @file    icm20602.c
 * @brief   ICM20602 6 轴 IMU 驱动实现 (Mahony 四元数互补滤波, 无 DMP)
 *
 * @note
 *   ── 移植来源 ──
 *   基于本仓库历史 mpu6050_soft.c (fc5a0db) 的 Mahony 解算框架改造。
 *   ICM20602 寄存器布局与 MPU6050 高度兼容, 主要差异:
 *     - I2C 地址: 0x69 (MPU6050 为 0x68; SA0 接高)
 *     - WHO_AM_I: 0x12 (MPU6050 为 0x68)
 *     - 数据寄存器 0x3B..0x48 布局完全一致 (AccXYZ + Temp2B + GyroXYZ)
 *     - 量程寄存器位定义一致 (本驱动用 ±500°/s + ±2g)
 *   I2C 后端复用 mspm0_i2c_write/read (硬件 I2C0, PA0/PA1)。
 *
 *   ── 硬件连接 ──
 *   I2C: PA0(SDA)/PA1(SCL), I2C0 400kHz, 与原 MPU6050 共用
 *   INT: PB4, 当前未接线; I2C 传输完成由控制器中断通知任务
 *
 *   ── 解算原理 (Mahony 四元数互补滤波) ──
 *     1) 约 1kHz 异步读取 6 轴原始数据 (突发 14 字节)
 *     2) 加速度计归一化 → 重力参考方向叉积求姿态误差
 *     3) PI 补偿陀螺仪 → 四元数积分 → 归一化
 *     4) 四元数 → pitch/roll/yaw (°)
 *   动态 Kp/Ki: 检测到剧烈运动 (|a|>1.2g) 时增大增益, 加快收敛。
 *   yaw 无磁力计绝对参考；使用 ZRU 零速更新、窗口去抖和连续 offset
 *   补偿抑制静止漂移，同时保留运动期间的真实积分。
 */

#include "ti_msp_dl_config.h"
#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>
#include <math.h>

#include "icm20602/icm20602.h"
#include "common/i2c_bus.h"    /* 硬件 I2C0 底层驱动 */
#include "common/delay.h"      /* delay_ms */

/* ═══════════════════════════════════════════════════════════════════════════
 *  I2C 寄存器读写 (基于 mspm0_i2c 硬件 I2C0)
 * ═══════════════════════════════════════════════════════════════════════════ */

/** @brief ICM20602 7 位 I2C 从机地址 (SA0 接高 → 0x69) */
#define ICM20602_ADDR        0x69

static void icm_write_reg(uint8_t reg, uint8_t data)
{
    (void)i2c0_write(ICM20602_ADDR, reg, 1, &data);
}

static uint8_t icm_read_reg(uint8_t reg)
{
    uint8_t tmp = 0;
    if (i2c0_read(ICM20602_ADDR, reg, 1, &tmp) != 0)
        return 0;
    return tmp;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  寄存器地址定义 (与 MPU6050 兼容部分直接沿用; ICM20602 独有已注明)
 * ═══════════════════════════════════════════════════════════════════════════ */
#define ICM20602_SMPLRT_DIV          0x19
#define ICM20602_CONFIG              0x1A
#define ICM20602_GYRO_CONFIG         0x1B
#define ICM20602_ACCEL_CONFIG        0x1C
#define ICM20602_ACCEL_CONFIG_2      0x1D  /* ICM20602 独有: 加速度低通滤波 */
#define ICM20602_FIFO_EN             0x23
#define ICM20602_INT_PIN_CFG         0x37
#define ICM20602_INT_ENABLE          0x38
#define ICM20602_INT_STATUS          0x3A
#define ICM20602_ACCEL_XOUT_H        0x3B
#define ICM20602_ACCEL_XOUT_L        0x3C
#define ICM20602_ACCEL_YOUT_H        0x3D
#define ICM20602_ACCEL_YOUT_L        0x3E
#define ICM20602_ACCEL_ZOUT_H        0x3F
#define ICM20602_ACCEL_ZOUT_L        0x40
#define ICM20602_TEMP_OUT_H          0x41
#define ICM20602_TEMP_OUT_L          0x42
#define ICM20602_GYRO_XOUT_H         0x43
#define ICM20602_GYRO_XOUT_L         0x44
#define ICM20602_GYRO_YOUT_H         0x45
#define ICM20602_GYRO_YOUT_L         0x46
#define ICM20602_GYRO_ZOUT_H         0x47
#define ICM20602_GYRO_ZOUT_L         0x48
#define ICM20602_USER_CTRL           0x6A
#define ICM20602_PWR_MGMT_1          0x6B
#define ICM20602_PWR_MGMT_2          0x6C
#define ICM20602_WHO_AM_I            0x75

/** WHO_AM_I 期望值 (ICM20602 = 0x12) */
#define ICM20602_WHO_AM_I_VAL        0x12

/* INT_PIN_CFG 位 */
#define BIT_ACTL                    0x80  /* 中断低有效 */
/* INT_ENABLE 位 */
#define BIT_DATA_RDY_EN             0x01  /* 数据就绪中断 */

/* 滤波器带宽 (CONFIG 寄存器 DLPF_CFG) */
typedef enum {
    Band_250Hz = 0x00, Band_184Hz, Band_92Hz, Band_41Hz,
    Band_20Hz, Band_10Hz, Band_5Hz, Band_360Hz
} filter_t;

/* 陀螺仪量程 (GYRO_CONFIG bit[4:3]) */
typedef enum {
    gyro_250  = 0x00, gyro_500  = 0x08,
    gyro_1000 = 0x10, gyro_2000 = 0x18
} gyro_config_t;

/* 加速度计量程 (ACCEL_CONFIG bit[4:3]) */
typedef enum {
    acc_2g  = 0x00, acc_4g  = 0x08,
    acc_8g  = 0x10, acc_16g = 0x18
} accel_config_t;

/* ═══════════════════════════════════════════════════════════════════════════
 *  模块状态
 * ═══════════════════════════════════════════════════════════════════════════ */

/** @brief 初始化完成标志 (0=未就绪, 1=就绪) */
static int g_icm20602_ready = 0;

/** @brief 三轴陀螺仪零漂 (启动时 256 次均值 + 运行时 ZRU 块平均) */
static float gyro_zero_x = 0.0f;
static float gyro_zero_y = 0.0f;
static float gyro_zero_z = 0.0f;

/* ═══════════════════════════════════════════════════════════════════════════
 *  Mahony 四元数解算内部状态 (静态, 跨调用保持)
 * ═══════════════════════════════════════════════════════════════════════════ */
static float q_w = 1.0f, q_x = 0.0f, q_y = 0.0f, q_z = 0.0f;
static float m_integralFBx = 0.0f, m_integralFBy = 0.0f, m_integralFBz = 0.0f;
static float m_last_acc_mag = 1.0f;   /* 上次加速度幅值 (g), 用于静止检测 */
static uint16_t m_stable_count = 0;    /* 静止稳定计数 */
static float m_quiet_sum_x = 0.0f;    /* 100ms 窗口内校准后三轴和 (LSB) */
static float m_quiet_sum_y = 0.0f;
static float m_quiet_sum_z = 0.0f;
static uint16_t m_quiet_count = 0;
static uint8_t m_motion_windows = 0;   /* 连续运动窗口计数（退出迟滞） */
static uint8_t m_acc_motion_count = 0; /* 连续加速度异常帧计数 */
static bool m_zru_still = false;       /* 去抖后静止状态 */
static int32_t m_zru_sum_x = 0;        /* ZRU 静止原始三轴累计 */
static int32_t m_zru_sum_y = 0;
static int32_t m_zru_sum_z = 0;
static uint16_t m_zru_count = 0;       /* ZRU 累计样本数 */
static float m_yaw_offset = 0.0f;      /* 补偿静止时四元数 X/Y 修正对 yaw 的耦合 */
static float m_held_yaw = 0.0f;
static bool m_yaw_holding = false;

/** @brief 1kHz 默认积分步长；仅首次调用或时间戳异常时使用。 */
#define MAHONY_DT_DEFAULT  0.001f

/** @brief 上次单调 cycle 时间戳；FreeRTOS tick + SysTick->VAL 组合。 */
static uint32_t m_last_cycle_stamp = 0;

/* 调试分支诊断状态：默认不改变历史解算行为。 */
static volatile icm20602_filter_mode_t m_filter_mode = ICM20602_FILTER_DIRECT_Z_YAW;
static icm20602_diag_t m_diag;
static uint32_t m_diag_sequence = 0;
static uint32_t m_diag_sample_count = 0;
static uint32_t m_diag_dt_fallback_count = 0;
static uint32_t m_diag_saturation_count = 0;
static uint16_t m_diag_max_abs_raw_gyr_z = 0;
static float m_diag_raw_gyro_angle_deg = 0.0f;
static float m_diag_mahony_angle_deg = 0.0f;
static float m_direct_yaw_deg = 0.0f;  /* 水平车专用：仅积分零偏修正后的 body-Z */
static float m_diag_last_raw_yaw = 0.0f;
static bool m_diag_last_raw_yaw_valid = false;

/**
 * @brief 陀螺量程与换算参数。
 * @note  实测 ±250°/s 模式在 180°阶跃时 raw_gyr_z 达 32511（99.2%满量程），
 *        缺少峰值余量，因此调试分支切换到 ±500°/s。
 */
#define GYRO_FULL_SCALE_DPS  500U
#define GYRO_LSB_PER_DPS     65.5f
#define GYRO_SCALE_RAD       ((1.0f / GYRO_LSB_PER_DPS) * 0.01745329252f)
#define GYRO_SATURATION_LSB  32000

/**
 * @brief Z 轴统一灵敏度系数。
 * @note  旧正/负系数 1.006374/1.011994 把转动用时零偏混入方向比例，
 *        4轮平衡往返验证双向偏差已消除；随后8轮长测的净转角约+1080°，
 *        物理零点读数为+4.7°，说明统一比例仍高约0.44%。按闭合量修正：
 *        1.009176 × 1074.5 / 1079.2 = 1.004781。
 */
#define GYRO_SCALE_Z         (GYRO_SCALE_RAD * 1.004781f)

/** @brief 加速度归一化系数: ±2g → 1/16384 g/LSB */
#define ACC_SCALE_2G     (1.0f / 16384.0f)

/* ═══════════════════════════════════════════════════════════════════════════
 *  INT 引脚宏 (复用 SysConfig 中 GPIO_MPU6050_INT 配置, 引脚命名未改)
 * ═══════════════════════════════════════════════════════════════════════════ */
#if defined(GPIO_MPU6050_INT_PIN_MPU6050_INT_PIN)
#define ICM_INT_PORT    GPIO_MPU6050_INT_PORT
#define ICM_INT_PIN     GPIO_MPU6050_INT_PIN_MPU6050_INT_PIN
#define ICM_INT_IIDX    GPIO_MPU6050_INT_PIN_MPU6050_INT_IIDX
#define ICM_INT_IRQN    GPIO_MPU6050_INT_INT_IRQN
#elif defined(GPIO_MPU6050_INT_PIN)
#define ICM_INT_PORT    GPIO_MPU6050_INT_PORT
#define ICM_INT_PIN     GPIO_MPU6050_INT_PIN
#define ICM_INT_IIDX    GPIO_MPU6050_INT_IIDX
#define ICM_INT_IRQN    GPIO_MPU6050_INT_IRQN
#else
#error "MPU6050 INT SysConfig macros not found. Check main.syscfg GPIO_MPU6050_INT pin configuration."
#endif

/* ═══════════════════════════════════════════════════════════════════════════
 *  寄存器初始化
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief ICM20602 寄存器配置
 *
 * 配置:
 *   - 复位 + 唤醒
 *   - 采样率 1kHz (SMPLRT_DIV=0)
 *   - 陀螺低通 92Hz (CONFIG=Band_92Hz)
 *   - 加速度低通 92Hz (ACCEL_CONFIG_2=Band_92Hz)
 *   - 陀螺 ±500°/s, 加速度 ±2g
 *   - FIFO 关闭
 *   - INT 引脚: 低有效 50us 脉冲 (INT_PIN_CFG=0x80), 兼容下降沿
 *   - Data_Ready 中断使能 (INT_ENABLE=0x01); 当前未接 INT, 仅配置寄存器
 *   - 时钟源: X 轴陀螺 PLL (PWR_MGMT_1=0x01)
 */
static void icm_register_init(void)
{
    uint8_t smplrt_div;

    icm_write_reg(ICM20602_PWR_MGMT_1, 0x80);  /* 复位 */
    delay_ms(100);
    icm_write_reg(ICM20602_PWR_MGMT_1, 0x00);  /* 唤醒 */
    delay_ms(10);

    /* 采样率: DLPF 使能后内部采样 1kHz, SMPLRT_DIV = 1kHz/rate - 1 */
    smplrt_div = (uint8_t)(1000 / 1000 - 1);   /* 1kHz → 0 (传感器最大输出) */
    icm_write_reg(ICM20602_SMPLRT_DIV, smplrt_div);

    /* DLPF: 1kHz 下用 92Hz (Band_92Hz), 滤波延迟小, 适合高速解算。
     * 旧 100Hz 用 5Hz; 1kHz 若仍用 5Hz 会严重滞后。 */
    icm_write_reg(ICM20602_CONFIG,         Band_92Hz);   /* 陀螺 DLPF 92Hz */
    icm_write_reg(ICM20602_GYRO_CONFIG,    gyro_500);    /* ±500°/s，避免原地旋转削顶 */
    icm_write_reg(ICM20602_ACCEL_CONFIG,   acc_2g);      /* ±2g */
    icm_write_reg(ICM20602_ACCEL_CONFIG_2, Band_92Hz);   /* 加速度 DLPF 92Hz */
    icm_write_reg(ICM20602_FIFO_EN,        0x00);         /* 关 FIFO */

    /* INT 引脚: 低有效, 推挽, 50us 脉冲 (不锁存) → 下降沿触发。
     * 当前未接 INT 脚, 仅配置寄存器; 轮询模式下不依赖此中断。 */
    icm_write_reg(ICM20602_INT_PIN_CFG, BIT_ACTL);        /* 0x80 */
    icm_write_reg(ICM20602_INT_ENABLE,  BIT_DATA_RDY_EN); /* 0x01 */

    icm_write_reg(ICM20602_USER_CTRL,   0x00);            /* 关 FIFO/I2C主 */
    icm_write_reg(ICM20602_PWR_MGMT_1,   0x01);           /* X 轴陀螺 PLL */
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  三轴陀螺软校准
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief 静止时采样 256 次三轴陀螺，取均值作为零点
 * @note  采样间隔 10ms，总耗时约 2.5s。需保持模块静止。
 *        运行时由 ZRU 每 1000 个静止样本重新块平均三轴零偏。
 */
static void icm_soft_calibrate_gyro(void)
{
    const uint16_t calibration_samples = 256;
    uint8_t data[6];
    float gx_sum = 0.0f, gy_sum = 0.0f, gz_sum = 0.0f;
    uint16_t valid_samples = 0;

    for (uint16_t i = 0; i < calibration_samples; i++) {
        if (i2c0_read(ICM20602_ADDR, ICM20602_GYRO_XOUT_H, 6, data) == 0) {
            int16_t gx_raw = ((int16_t)data[0] << 8) | data[1];
            int16_t gy_raw = ((int16_t)data[2] << 8) | data[3];
            int16_t gz_raw = ((int16_t)data[4] << 8) | data[5];
            gx_sum += (float)gx_raw;
            gy_sum += (float)gy_raw;
            gz_sum += (float)gz_raw;
            valid_samples++;
        }
        delay_ms(10);
    }

    if (valid_samples > 0U) {
        gyro_zero_x = gx_sum / (float)valid_samples;
        gyro_zero_y = gy_sum / (float)valid_samples;
        gyro_zero_z = gz_sum / (float)valid_samples;
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Mahony 四元数解算
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief 读取 6 轴原始数据 + Mahony 四元数解算 → 更新内部 pitch/roll/yaw
 *
 * 数据来源: 从 0x3B 突发读 14 字节 (AccX/Y/Z + 温度2B + GyroX/Y/Z)
 * 算法: 标准 Mahony 互补滤波 + ZRU 静止零角速度更新
 *
 * @param  buf  14 字节原始数据 (0x3B..0x48: AccXYZ + Temp + GyroXYZ)
 * @param  out  姿态输出 (°)
 * @return 0=成功
 */
static float wrap_angle_deg(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static int32_t float_to_scaled_i32(float value, float scale)
{
    float scaled = value * scale;
    return (scaled >= 0.0f) ? (int32_t)(scaled + 0.5f)
                            : (int32_t)(scaled - 0.5f);
}

static int icm_mahony_solve(const uint8_t buf[14], icm_attitude_t *out)
{
    int16_t acc_x, acc_y, acc_z;
    int16_t temp_raw;
    int16_t gyr_x, gyr_y, gyr_z;
    float ax, ay, az, gx, gy, gz;
    float base_gz;
    float acc_norm = 1.0f;
    float recipNorm;
    float qDot1, qDot2, qDot3, qDot4;
    float twoKp, twoKi;
    float halfex = 0.0f, halfey = 0.0f, halfez = 0.0f;
    float dt;
    uint32_t dt_measured_us = 1000U;
    bool dt_fallback = false;
    bool is_still = false;
    icm20602_filter_mode_t filter_mode;

    taskENTER_CRITICAL();
    filter_mode = m_filter_mode;
    taskEXIT_CRITICAL();

    acc_x = ((int16_t)buf[0]  << 8) | buf[1];
    acc_y = ((int16_t)buf[2]  << 8) | buf[3];
    acc_z = ((int16_t)buf[4]  << 8) | buf[5];
    temp_raw = ((int16_t)buf[6] << 8) | buf[7];
    gyr_x = ((int16_t)buf[8]  << 8) | buf[9];
    gyr_y = ((int16_t)buf[10] << 8) | buf[11];
    gyr_z = ((int16_t)buf[12] << 8) | buf[13];

    /* ── 计算真实 dt (s) ──
     * 仅读 SysTick->VAL 无法判断跨过几个 1ms reload；旧实现偶发把周期误判。
     * 组合 FreeRTOS tick 与 SysTick->VAL 得到单调 cycle 时间戳。 */
    TickType_t tick_a, tick_b;
    uint32_t systick_val;
    do {
        tick_a = xTaskGetTickCount();
        systick_val = SysTick->VAL;
        tick_b = xTaskGetTickCount();
    } while (tick_a != tick_b);

    uint32_t cycles_per_tick = SysTick->LOAD + 1U;
    uint32_t cycle_stamp = (uint32_t)tick_a * cycles_per_tick +
                           (cycles_per_tick - 1U - systick_val);
    if (m_last_cycle_stamp == 0U) {
        dt = MAHONY_DT_DEFAULT;
    } else {
        uint32_t delta_cycles = cycle_stamp - m_last_cycle_stamp;
        dt = (float)delta_cycles / (float)CPUCLK_FREQ;
        dt_measured_us = (uint32_t)(dt * 1000000.0f + 0.5f);
        if (dt < 0.0002f || dt > 0.005f) {
            dt = MAHONY_DT_DEFAULT;
            dt_fallback = true;
            m_diag_dt_fallback_count++;
        }
    }
    m_last_cycle_stamp = cycle_stamp;

    /* ── 单位换算 ──
     * 加速度: LSB / 16384 → g (±2g 量程)
     * 陀螺:   LSB / 65.5 × π/180 → rad/s (±500°/s) */
    ax = (float)acc_x * ACC_SCALE_2G;
    ay = (float)acc_y * ACC_SCALE_2G;
    az = (float)acc_z * ACC_SCALE_2G;
    /* 保留三轴零偏的小数部分；Z 轴使用正反方向统一比例。 */
    float corrected_gz_lsb = (float)gyr_z - gyro_zero_z;
    gx = ((float)gyr_x - gyro_zero_x) * GYRO_SCALE_RAD;
    gy = ((float)gyr_y - gyro_zero_y) * GYRO_SCALE_RAD;
    gz = corrected_gz_lsb * GYRO_SCALE_Z;
    base_gz = gz;

    /* 统计接近满量程的样本，阈值保留约 2.3% 峰值余量。 */
    {
        int32_t abs_raw_gz = (gyr_z < 0) ? -(int32_t)gyr_z : (int32_t)gyr_z;
        if ((uint32_t)abs_raw_gz > m_diag_max_abs_raw_gyr_z) {
            m_diag_max_abs_raw_gyr_z = (uint16_t)abs_raw_gz;
        }
        if (abs_raw_gz >= GYRO_SATURATION_LSB) {
            m_diag_saturation_count++;
        }
    }

    /* ── 动态 Kp/Ki: 保留历史行为供基线测试 ── */
    acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (acc_norm > 1.2f) {
        twoKp = 30.0f;
        twoKi = 0.1f;
    } else {
        twoKp = 20.0f;
        twoKi = 0.05f;
    }

    /* ── ZRU: 三轴静止零角速度更新 ──
     * 用 100ms 三轴窗口均值区分噪声与真实慢转动。三维运动时任一轴
     * 超过 2°/s 立即退出；静止时三轴角速度归零并块平均更新零偏。 */
    {
        const float ACC_MAG_THRESHOLD = 0.05f;
        const float ACC_DZ_THRESHOLD  = 0.03f;
        const float GYRO_SPIKE_LSB    = 2.0f * GYRO_LSB_PER_DPS;
        const float QUIET_ENTER_DPS   = 0.10f;
        const float QUIET_EXIT_DPS    = 0.20f;
        const uint16_t QUIET_WINDOW   = 100;
        const uint16_t ZRU_BLOCK_SAMPLES = 1000;

        float acc_mag = sqrtf(ax * ax + ay * ay + az * az);
        float acc_mag_dz = fabsf(acc_mag - m_last_acc_mag);
        float corrected_gx_lsb = (float)gyr_x - gyro_zero_x;
        float corrected_gy_lsb = (float)gyr_y - gyro_zero_y;
        m_last_acc_mag = acc_mag;

        bool accel_still = (fabsf(acc_mag - 1.0f) < ACC_MAG_THRESHOLD) &&
                           (acc_mag_dz < ACC_DZ_THRESHOLD);
        bool gyro_spike = fabsf(corrected_gx_lsb) > GYRO_SPIKE_LSB ||
                          fabsf(corrected_gy_lsb) > GYRO_SPIKE_LSB ||
                          fabsf(corrected_gz_lsb) > GYRO_SPIKE_LSB;

        if (gyro_spike) {
            m_zru_still = false;
            m_motion_windows = 0;
            m_quiet_sum_x = 0.0f;
            m_quiet_sum_y = 0.0f;
            m_quiet_sum_z = 0.0f;
            m_quiet_count = 0;
        } else if (!accel_still) {
            if (m_acc_motion_count < 20U) m_acc_motion_count++;
            if (m_acc_motion_count >= 20U) m_zru_still = false;
            m_quiet_sum_x = 0.0f;
            m_quiet_sum_y = 0.0f;
            m_quiet_sum_z = 0.0f;
            m_quiet_count = 0;
        } else {
            m_acc_motion_count = 0;
            m_quiet_sum_x += corrected_gx_lsb;
            m_quiet_sum_y += corrected_gy_lsb;
            m_quiet_sum_z += corrected_gz_lsb;
            m_quiet_count++;
            if (m_quiet_count >= QUIET_WINDOW) {
                float inv = 1.0f / ((float)m_quiet_count * GYRO_LSB_PER_DPS);
                float mean_x = m_quiet_sum_x * inv;
                float mean_y = m_quiet_sum_y * inv;
                float mean_z = m_quiet_sum_z * inv;
                float mean_norm = sqrtf(mean_x * mean_x + mean_y * mean_y +
                                        mean_z * mean_z);
                if (!m_zru_still) {
                    if (mean_norm < QUIET_ENTER_DPS) {
                        m_zru_still = true;
                        m_motion_windows = 0;
                    }
                } else if (mean_norm > QUIET_EXIT_DPS) {
                    if (++m_motion_windows >= 2U) {
                        m_zru_still = false;
                        m_motion_windows = 0;
                    }
                } else {
                    m_motion_windows = 0;
                }
                m_quiet_sum_x = 0.0f;
                m_quiet_sum_y = 0.0f;
                m_quiet_sum_z = 0.0f;
                m_quiet_count = 0;
            }
        }

        is_still = m_zru_still;
        if (is_still) {
            if (m_stable_count < 60000U) m_stable_count++;
            if (accel_still) {
                m_zru_sum_x += gyr_x;
                m_zru_sum_y += gyr_y;
                m_zru_sum_z += gyr_z;
                m_zru_count++;
                if (m_zru_count >= ZRU_BLOCK_SAMPLES) {
                    gyro_zero_x = (float)m_zru_sum_x / (float)m_zru_count;
                    gyro_zero_y = (float)m_zru_sum_y / (float)m_zru_count;
                    gyro_zero_z = (float)m_zru_sum_z / (float)m_zru_count;
                    m_zru_sum_x = 0;
                    m_zru_sum_y = 0;
                    m_zru_sum_z = 0;
                    m_zru_count = 0;
                }
            }
            gx = 0.0f;
            gy = 0.0f;
            gz = 0.0f;
        } else {
            m_stable_count = 0;
            m_zru_sum_x = 0;
            m_zru_sum_y = 0;
            m_zru_sum_z = 0;
            m_zru_count = 0;
        }
    }

    /* 独立累计零偏/比例修正后的 Z 轴角度，供闭合误差与 Mahony 输出对照。
     * ZRU 确认静止后不再累计，避免静止残余噪声掩盖运动误差。 */
    if (!is_still) {
        float delta_yaw_deg = base_gz * dt * 57.29578f;
        m_diag_raw_gyro_angle_deg += delta_yaw_deg;
        m_direct_yaw_deg = wrap_angle_deg(m_direct_yaw_deg + delta_yaw_deg);
    }

    /* ── 加速度归一化 ── */
    recipNorm = 1.0f / sqrtf(ax * ax + ay * ay + az * az);
    if (isnan(recipNorm) || isinf(recipNorm) || recipNorm == 0.0f) {
        recipNorm = 1.0f;
        ax = 0.0f; ay = 0.0f; az = 1.0f;
    }
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    /* ── 重力参考方向 (当前四元数预测) + 误差叉积 + PI 补偿 ── */
    {
        float q0q0 = q_w * q_w;
        float q0q1 = q_w * q_x;
        float q0q2 = q_w * q_y;
        float q1q3 = q_x * q_z;
        float q2q3 = q_y * q_z;
        float q3q3 = q_z * q_z;

        float halfvx = q1q3 - q0q2;
        float halfvy = q0q1 + q2q3;
        float halfvz = q0q0 - 0.5f + q3q3;

        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);
        halfez = (ax * halfvy - ay * halfvx);

        if (twoKi > 0.0f) {
            m_integralFBx += twoKi * halfex * dt;
            m_integralFBy += twoKi * halfey * dt;
            gx += m_integralFBx;
            gy += m_integralFBy;

            if (filter_mode == ICM20602_FILTER_LEGACY) {
                m_integralFBz += twoKi * halfez * dt;
                gz += m_integralFBz;
            } else {
                /* A/B 模式：禁止加速度误差经 Z 轴 PI 注入 yaw。 */
                m_integralFBz = 0.0f;
            }
        } else {
            m_integralFBx = 0.0f;
            m_integralFBy = 0.0f;
            m_integralFBz = 0.0f;
        }
        gx += twoKp * halfex;
        gy += twoKp * halfey;
        if (filter_mode == ICM20602_FILTER_LEGACY) {
            gz += twoKp * halfez;
        }
    }

    /* ── 标准 Mahony：用完成 PI 反馈后的角速度计算四元数微分 ──
     * 旧实现先算 qDot，随后修改 gx/gy/gz 却未重算，同时又把未乘增益的
     * half-error 直接加到 qDot，会把加速度误差持续注入 yaw。 */
    qDot1 = 0.5f * (-q_x * gx - q_y * gy - q_z * gz);
    qDot2 = 0.5f * ( q_w * gx + q_y * gz - q_z * gy);
    qDot3 = 0.5f * ( q_w * gy - q_x * gz + q_z * gx);
    qDot4 = 0.5f * ( q_w * gz + q_x * gy - q_y * gx);

    /* ── 四元数积分 ──
     * 三轴零漂由启动 256 次均值 + 运行时 ZRU 块平均和零速约束抑制。 */
    q_w += qDot1 * dt;
    q_x += qDot2 * dt;
    q_y += qDot3 * dt;
    q_z += qDot4 * dt;

    /* ── 归一化四元数 ── */
    recipNorm = 1.0f / sqrtf(q_w * q_w + q_x * q_x + q_y * q_y + q_z * q_z);
    if (isnan(recipNorm) || isinf(recipNorm)) {
        q_w = 1.0f; q_x = 0.0f; q_y = 0.0f; q_z = 0.0f;
        recipNorm = 1.0f;
    }
    q_w *= recipNorm;
    q_x *= recipNorm;
    q_y *= recipNorm;
    q_z *= recipNorm;

    /* ── 四元数 → 欧拉角 (Z-Y-X) ──
     * 静止时保持 yaw 并同步更新 offset；恢复运动后连续、无跳变。 */
    out->roll  = atan2f(2.0f * (q_w * q_x + q_y * q_z),
                        1.0f - 2.0f * (q_x * q_x + q_y * q_y)) * 57.29578f;
    out->pitch = asinf(2.0f * (q_w * q_y - q_z * q_x)) * 57.29578f;

    float raw_yaw = atan2f(2.0f * (q_w * q_z + q_x * q_y),
                           1.0f - 2.0f * (q_y * q_y + q_z * q_z)) * 57.29578f;

    /* 解卷绕 Mahony 原始 yaw，避免 ±180° 回绕掩盖多圈累计误差。 */
    if (m_diag_last_raw_yaw_valid) {
        m_diag_mahony_angle_deg += wrap_angle_deg(raw_yaw - m_diag_last_raw_yaw);
    } else {
        m_diag_last_raw_yaw_valid = true;
    }
    m_diag_last_raw_yaw = raw_yaw;

    if (is_still) {
        if (!m_yaw_holding) {
            m_held_yaw = wrap_angle_deg(raw_yaw + m_yaw_offset);
            m_yaw_holding = true;
        }
        /* 持续调整 offset，使退出静止时 raw+offset 与保持值连续。 */
        m_yaw_offset = wrap_angle_deg(m_held_yaw - raw_yaw);
        out->yaw = m_held_yaw;
    } else {
        m_yaw_holding = false;
        out->yaw = wrap_angle_deg(raw_yaw + m_yaw_offset);
    }

    /* 水平小车 A/B 模式：yaw 只由零偏修正后的 body-Z 积分得到，
     * 完全隔离 roll/pitch Mahony 加速度反馈对欧拉 yaw 的耦合。 */
    if (filter_mode == ICM20602_FILTER_DIRECT_Z_YAW) {
        out->yaw = m_direct_yaw_deg;
    }

    /* 发布整数缩放诊断快照；临界区只覆盖结构体复制，不包围浮点解算。 */
    {
        icm20602_diag_t diag = {0};
        m_diag_sample_count++;
        diag.sequence = ++m_diag_sequence;
        diag.sample_count = m_diag_sample_count;
        diag.dt_fallback_count = m_diag_dt_fallback_count;
        diag.saturation_count = m_diag_saturation_count;
        diag.dt_measured_us = dt_measured_us;
        diag.dt_used_us = (uint32_t)(dt * 1000000.0f + 0.5f);
        diag.corrected_gz_mdps = float_to_scaled_i32(base_gz * 57.29578f, 1000.0f);
        diag.feedback_gz_mdps = float_to_scaled_i32(gz * 57.29578f, 1000.0f);
        diag.gyro_zero_z_milli_lsb = float_to_scaled_i32(gyro_zero_z, 1000.0f);
        diag.raw_gyro_angle_deg10 = float_to_scaled_i32(m_diag_raw_gyro_angle_deg, 10.0f);
        diag.mahony_angle_deg10 = float_to_scaled_i32(m_diag_mahony_angle_deg, 10.0f);
        diag.sensor_yaw_deg10 = float_to_scaled_i32(out->yaw, 10.0f);
        diag.halfez_u6 = float_to_scaled_i32(halfez, 1000000.0f);
        diag.integral_fbz_urad_s = float_to_scaled_i32(m_integralFBz, 1000000.0f);
        diag.raw_gyr_z = gyr_z;
        diag.raw_temp = temp_raw;
        diag.max_abs_raw_gyr_z = m_diag_max_abs_raw_gyr_z;
        diag.accel_norm_mg = (uint16_t)(acc_norm * 1000.0f + 0.5f);
        diag.full_scale_dps = GYRO_FULL_SCALE_DPS;
        diag.filter_mode = (uint8_t)filter_mode;
        diag.still = is_still;

        taskENTER_CRITICAL();
        m_diag = diag;
        taskEXIT_CRITICAL();
    }

    (void)dt_fallback; /* 具体次数已累计到诊断快照。 */
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  公开接口
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  初始化 ICM20602 (寄存器配置 + 三轴陀螺软校准)
 * @return 0=成功, -1=I2C 通信异常, -2=WHO_AM_I 不匹配
 *
 * @note   流程:
 *         1) I2C 总线初始化 + 死锁恢复
 *         2) 寄存器配置 (采样率 1kHz, 量程 ±500°/s + ±2g)
 *         3) WHO_AM_I 校验 (期望 0x12)
 *         4) 三轴陀螺软校准 (256×10ms ≈ 2.56s)
 *         5) 清 INT 状态残留, 标记就绪
 *
 *         初始化时间: ~1.2s (主要耗时在软校准采样)
 */
int icm20602_init(void)
{
    uint8_t whoami;

    g_icm20602_ready = 0;

    /* ── I2C 总线初始化 + 死锁恢复 ── */
    i2c0_init();
    if (!DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_0)) {
        i2c0_sda_unlock();
    }

    /* ── 寄存器配置 ── */
    icm_register_init();

    /* ── 校验通信 (WHO_AM_I 应为 0x12) ── */
    whoami = icm_read_reg(ICM20602_WHO_AM_I);
    if (whoami != ICM20602_WHO_AM_I_VAL) {
        return -2;
    }

    /* ── 三轴陀螺软校准 ── */
    icm_soft_calibrate_gyro();

    /* ── 清 INT 状态残留 ── */
    (void)icm_read_reg(ICM20602_INT_STATUS);

    g_icm20602_ready = 1;
    return 0;
}

int icm20602_is_ready(void)
{
    return g_icm20602_ready;
}

bool icm20602_get_diagnostics(icm20602_diag_t *out)
{
    if (out == NULL || m_diag_sample_count == 0U) {
        return false;
    }

    taskENTER_CRITICAL();
    *out = m_diag;
    taskEXIT_CRITICAL();
    return true;
}

void icm20602_reset_diagnostics(void)
{
    taskENTER_CRITICAL();
    m_diag_sequence = 0U;
    m_diag_sample_count = 0U;
    m_diag_dt_fallback_count = 0U;
    m_diag_saturation_count = 0U;
    m_diag_max_abs_raw_gyr_z = 0U;
    m_diag_raw_gyro_angle_deg = 0.0f;
    m_diag_mahony_angle_deg = 0.0f;
    m_diag_last_raw_yaw = 0.0f;
    m_diag_last_raw_yaw_valid = false;
    {
        icm20602_diag_t empty = {0};
        m_diag = empty;
    }
    taskEXIT_CRITICAL();
}

bool icm20602_set_filter_mode(icm20602_filter_mode_t mode)
{
    if (mode != ICM20602_FILTER_LEGACY &&
        mode != ICM20602_FILTER_NO_Z_ACCEL &&
        mode != ICM20602_FILTER_DIRECT_Z_YAW) {
        return false;
    }

    taskENTER_CRITICAL();
    if (mode == ICM20602_FILTER_DIRECT_Z_YAW &&
        m_filter_mode != ICM20602_FILTER_DIRECT_Z_YAW) {
        /* 在线切换时从当前输出起步，避免姿态服务看到角度阶跃。 */
        m_direct_yaw_deg = (float)m_diag.sensor_yaw_deg10 * 0.1f;
    }
    m_filter_mode = mode;
    if (mode != ICM20602_FILTER_LEGACY) {
        m_integralFBz = 0.0f;
    }
    taskEXIT_CRITICAL();
    return true;
}

icm20602_filter_mode_t icm20602_get_filter_mode(void)
{
    return m_filter_mode;
}

int icm20602_get_attitude(icm_attitude_t *out)
{
    uint8_t buf[14];

    if (out == NULL) {
        return -1;
    }
    if (!g_icm20602_ready) {
        return -2;
    }
    if (i2c0_read(ICM20602_ADDR, ICM20602_ACCEL_XOUT_H, 14, buf) != 0) {
        return -1;
    }
    return icm_mahony_solve(buf, out);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  异步读取 (1kHz 高频, I2C 中断驱动)
 * ═══════════════════════════════════════════════════════════════════════════ */

static uint8_t g_async_buf[14];   /* 异步读接收缓冲区 (模块持有) */

int icm20602_async_start(void)
{
    if (!g_icm20602_ready) {
        return -1;
    }
    return i2c0_read_async(ICM20602_ADDR, ICM20602_ACCEL_XOUT_H, 14, g_async_buf);
}

bool icm20602_async_is_complete(void)
{
    return (i2c0_async_get_status() == I2C0_ASYNC_RX_COMPLETE);
}

int icm20602_async_finish(icm_attitude_t *out)
{
    if (out == NULL) {
        return -1;
    }
    if (i2c0_async_get_status() != I2C0_ASYNC_RX_COMPLETE) {
        return -1;   /* 未完成或出错 */
    }
    /* 复位异步状态为 IDLE, 允许下一次启动 */
    return icm_mahony_solve(g_async_buf, out);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  中断接口
 *  ── ICM20602 INT 引脚 (PB4): 保留框架, 当前未接线 ──
 *  ── I2C0 控制器中断: 异步读取完成通知, 1kHz 模式必需 ──
 * ═══════════════════════════════════════════════════════════════════════════ */

void icm20602_int_enable(void)
{
    /* ICM20602 INT 引脚 (PB4) 中断: 保留框架, 当前未接线。
     * I2C0 控制器中断 (异步读) 改由 attitude_task 在 icm20602_init() 后
     * 调用 i2c0_enable_int() 使能, 避免 i2c0_init() 的 reset 清零 IMASK。 */
    NVIC_ClearPendingIRQ(ICM_INT_IRQN);
    NVIC_SetPriority(ICM_INT_IRQN, 3);
    NVIC_EnableIRQ(ICM_INT_IRQN);
}

int icm20602_int_is_pending(void)
{
    return (DL_GPIO_getPendingInterrupt(ICM_INT_PORT) == ICM_INT_IIDX);
}

void icm20602_int_clear(void)
{
    DL_GPIO_clearInterruptStatus(ICM_INT_PORT, ICM_INT_PIN);
}
