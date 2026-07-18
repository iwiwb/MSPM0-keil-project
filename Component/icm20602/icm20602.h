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
 *   pitch/roll 使用 Mahony 四元数互补滤波；yaw 面向水平两轮车，独立积分
 *   ZRU 零偏修正后的 Z 轴角速度，避免线加速度反馈耦合。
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

/** IMU yaw 角速度方向符号 ±1: 云台前馈方向相反时改为 -1。
 *  ICM20602 安装使 Z 轴对应偏航轴时默认 1。 */
#define IMU_YAW_GYRO_SIGN       1

/**
 * @brief 欧拉角姿态输出 (单位: °)
 * @note  icm20602_get_attitude() 成功返回 0 时填充。Z-Y-X 旋转顺序。
 *        与原 mpu_attitude_t 字段一致, 便于 attitude_service 复用。 */
typedef struct {
    float pitch;   /**< 俯仰角 (°) */
    float roll;    /**< 横滚角 (°) */
    float yaw;     /**< 偏航角 (°) */
    float yaw_rate_dps; /**< yaw 角速度 (°/s, 零偏修正后 Z 轴; 云台前馈用) */
} icm_attitude_t;

/**
 * @brief  初始化 ICM20602 (寄存器配置 + 三轴陀螺软校准)
 * @return 0=成功, 非0=失败 (I2C 通信异常 / WHO_AM_I 不匹配)
 * @note   耗时约 2.9s (主要耗时在三轴软校准 256×10ms 采样)
 *         需先调用 SYSCFG_DL_init(); INT 使能可选 (轮询模式下不需要)
 */
int icm20602_init(void);

/**
 * @brief  查询 ICM20602 是否已就绪
 * @return 1=就绪, 0=未就绪
 */
int icm20602_is_ready(void);

/**
 * @brief  读取 6 轴原始数据 + Mahony 四元数解算 → pitch/roll/yaw
 * @param  out  姿态输出指针 (成功时填充, 单位: °)
 * @return 0=成功, -1=I2C 读取失败, -2=未就绪
 * @note   支持同步低频读取；生产任务使用约1kHz异步I2C读取。内部组合
 *         FreeRTOS tick 与 SysTick 计算真实 dt，避免调度抖动导致比例失真。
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
