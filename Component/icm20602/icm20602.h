/**
 * @file    icm20602.h
 * @brief   ICM20602 6 轴 IMU 驱动接口 (Mahony 软件姿态解算, 无 DMP)
 *
 * @note
 *   ── 硬件连接 ──
 *   I2C 总线: I2C0 (SysConfig 名 "I2C_MPU6050", 快速模式 400kHz)
 *             引脚 PA0(SDA)/PA1(SCL), 与原 MPU6050 共用硬件 I2C0
 *   INT 引脚: PB4 (SysConfig 名 "GPIO_MPU6050_INT"), 当前未接线
 *             保留 INT 接口框架, 读取任务用 10ms 定时轮询驱动
 *
 *   ── 芯片说明 ──
 *   ICM20602 是 InvenSense 6 轴 IMU (3 轴陀螺 + 3 轴加速度), 无内置 DMP。
 *   寄存器布局与 MPU6050 高度兼容, WHO_AM_I=0x12, 默认 I2C 地址 0x69。
 *   yaw 角需 MCU 端软件解算 (本驱动用 Mahony 四元数互补滤波)。
 *
 *   ── 使用说明 ──
 *   @code
 *   icm20602_int_enable();            // 使能 INT 引脚中断 (可选)
 *   if (icm20602_init() == 0) {       // 初始化 + 软校准
 *       mpu_attitude_t att;
 *       icm20602_get_attitude(&att);  // 读 6 轴 + Mahony 解算 → pitch/roll/yaw
 *   }
 *   @endcode
 */
#ifndef _ICM20602_H_
#define _ICM20602_H_

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief 欧拉角姿态输出 (单位: °)
 * @note  icm20602_get_attitude() 成功返回 0 时填充。Z-Y-X 旋转顺序。
 *        与原 mpu_attitude_t 字段一致, 便于 attitude_service 复用。 */
typedef struct {
    float pitch;   /**< 俯仰角 (°) */
    float roll;    /**< 横滚角 (°) */
    float yaw;     /**< 偏航角 (°) */
} icm_attitude_t;

/**
 * @brief yaw 解算 A/B 调试模式。
 * @note  当前默认 DIRECT_Z_YAW；LEGACY/NO_Z_ACCEL 保留用于对照车辆运动时
 *        加速度误差经 Mahony 姿态反馈耦合进 yaw 的影响。
 */
typedef enum {
    ICM20602_FILTER_LEGACY = 0,
    ICM20602_FILTER_NO_Z_ACCEL = 1,
    ICM20602_FILTER_DIRECT_Z_YAW = 2
} icm20602_filter_mode_t;

/**
 * @brief ICM20602 只读诊断快照，全部使用整数缩放以避免串口浮点格式化。
 */
typedef struct {
    uint32_t sequence;                 /**< 快照序号 */
    uint32_t sample_count;             /**< 已完成解算帧数 */
    uint32_t dt_fallback_count;        /**< dt 异常回退 1ms 次数 */
    uint32_t saturation_count;         /**< |raw_gyr_z| >= 32000 次数 */
    uint32_t dt_measured_us;           /**< 本帧测得采样间隔 (us) */
    uint32_t dt_used_us;               /**< 本帧实际积分间隔 (us) */
    int32_t corrected_gz_mdps;         /**< 零偏/比例修正后 Z 角速度 (0.001°/s) */
    int32_t feedback_gz_mdps;          /**< Mahony 反馈后 Z 角速度 (0.001°/s) */
    int32_t gyro_zero_z_milli_lsb;     /**< 当前 Z 零偏 (0.001 LSB) */
    int32_t raw_gyro_angle_deg10;      /**< ZRU 约束的原始陀螺累计角 (0.1°，不回绕) */
    int32_t mahony_angle_deg10;        /**< Mahony raw yaw 解卷绕累计角 (0.1°) */
    int32_t sensor_yaw_deg10;          /**< held-yaw 处理后的传感器 yaw (0.1°) */
    int32_t halfez_u6;                 /**< Mahony Z 轴重力误差 ×1e6 */
    int32_t integral_fbz_urad_s;       /**< Z 轴积分反馈 (1e-6 rad/s) */
    int16_t raw_gyr_z;                 /**< 原始 Z 轴陀螺 LSB */
    int16_t raw_temp;                  /**< 原始温度寄存器值 */
    uint16_t max_abs_raw_gyr_z;        /**< 复位统计以来最大 |raw_gyr_z| */
    uint16_t accel_norm_mg;            /**< 加速度模长 (mg) */
    uint16_t full_scale_dps;           /**< 当前陀螺满量程 (°/s) */
    uint8_t filter_mode;               /**< icm20602_filter_mode_t */
    bool still;                        /**< ZRU 判定静止 */
} icm20602_diag_t;

/**
 * @brief  初始化 ICM20602 (寄存器配置 + Z 轴陀螺软校准)
 * @return 0=成功, 非0=失败 (I2C 通信异常 / WHO_AM_I 不匹配)
 * @note   耗时约 1.2s (主要耗时在 Z 轴软校准 100×10ms 采样)
 *         需先调用 SYSCFG_DL_init(); INT 使能可选 (轮询模式下不需要)
 */
int icm20602_init(void);

/**
 * @brief  查询 ICM20602 是否已就绪
 * @return 1=就绪, 0=未就绪
 */
int icm20602_is_ready(void);

/** 获取最新诊断快照。false 表示参数无效或尚无解算样本。 */
bool icm20602_get_diagnostics(icm20602_diag_t *out);

/** 清除诊断累计角、最大值及错误计数，不改变姿态解算状态。 */
void icm20602_reset_diagnostics(void);

/** 设置/读取 yaw 解算 A/B 调试模式。 */
bool icm20602_set_filter_mode(icm20602_filter_mode_t mode);
icm20602_filter_mode_t icm20602_get_filter_mode(void);

/**
 * @brief  读取 6 轴原始数据 + Mahony 四元数解算 → pitch/roll/yaw
 * @param  out  姿态输出指针 (成功时填充, 单位: °)
 * @return 0=成功, -1=I2C 读取失败, -2=未就绪
 * @note   建议以固定周期 (10ms/100Hz) 调用。内部用 get_time_ms() 计算
 *         真实 dt 做积分, 避免轮询周期不准导致 yaw 比例失真。
 *         内部突发读 14 字节 (0x3B..0x48: AccXYZ + Temp + GyroXYZ)。
 */
int icm20602_get_attitude(icm_attitude_t *out);

/* ── 异步读取 (1kHz 高频, I2C 中断驱动) ── */

/**
 * @brief  启动一次异步 I2C 读取 (非阻塞, 立即返回)
 * @return 0=已启动, -1=忙/出错
 * @note   启动后 CPU 可做其他事; 完成后用 icm20602_async_is_complete() 轮询,
 *         完成后调 icm20602_async_finish() 做解算并填充 out。
 *         需先调 icm20602_int_enable() 使能 I2C 中断。
 */
int icm20602_async_start(void);

/** 查询异步读取是否完成。true=数据就绪可解算。 */
bool icm20602_async_is_complete(void);

/**
 * @brief  取回异步读取结果并做 Mahony 解算
 * @param  out  姿态输出
 * @return 0=成功, -1=读取出错/未完成
 * @note   必须在 icm20602_async_is_complete() 为 true 后调用。
 */
int icm20602_async_finish(icm_attitude_t *out);

/* ── INT 引脚接口 (保留框架, 当前未接线, 轮询模式下不依赖) ── */

/** 使能 INT 引脚中断 (下降沿)。在 SYSCFG_DL_init() 之后调用。 */
void icm20602_int_enable(void);

/** 检测 INT 中断是否待处理。非0=有待处理中断。 */
int icm20602_int_is_pending(void);

/** 清除 INT 中断标记。 */
void icm20602_int_clear(void);

#endif /* _ICM20602_H_ */
