/**
 * @file    f32c.h
 * @brief   F32C 无刷电机 (FOC 云台) 串口协议驱动接口
 *
 * @details
 *   协议帧: 帧头(7A) + 地址(1B) + 功能码(1B) + 数据位(nB) + BCC(1B) + 帧尾(7B)
 *   BCC: 从帧头 7A 到最后一个数据字节逐字节 XOR。
 *   总线式 ID 寻址: 偏航+俯仰两台电机并联挂在 UART2, 用不同 ID 区分。
 *   指令间隔需 >=1ms (电机端 DMA 空闲中断), 由本驱动自动保证。
 *
 *   默认配置: 115200 8N1, 电机出厂 ID=2; 双电机需预先用上位机设成不同 ID。
 *   速度模式: 功能码 01, 数据为有符号 int16 RPM (负数补码), 范围 0~1000 RPM。
 *
 *   使用流程: f32c_init() (发使能+速度模式) → 循环 f32c_set_speed_rpm()。
 */
#ifndef F32C_H
#define F32C_H

#include <stdint.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  可调配置 (实机按实际电机 ID 修改)
 * ═══════════════════════════════════════════════════════════════════════════ */
/** 偏航 (pan) 电机 ID, 需与上位机预先设定一致 */
#define F32C_PAN_ID            1
/** 俯仰 (tilt) 电机 ID, 需与上位机预先设定一致 */
#define F32C_TILT_ID           2

/** 电机最大转速 RPM (手册: 0~1000) */
#define F32C_MAX_RPM           1000
/** 指令间最小间隔 ms (手册第6章: 多电机级联需 >=1ms) */
#define F32C_FRAME_GAP_MS      1

/* 控制模式选择码 (功能码 00 的 2 字节数据) */
#define F32C_MODE_SPEED        0x0000   /* 速度模式 */
#define F32C_MODE_MULTI_T      0x0001   /* 多圈位置 (T 型轨迹) */
#define F32C_MODE_SINGLE_T     0x0002   /* 单圈绝对位置 (T 型轨迹) */
#define F32C_MODE_MULTI        0x0003   /* 多圈位置 (直通) */
#define F32C_MODE_SINGLE       0x0004   /* 单圈绝对位置 (直通) */

/* 功能码 */
#define F32C_FUNC_MODE         0x00
#define F32C_FUNC_SPEED        0x01
#define F32C_FUNC_DISABLE      0x05
#define F32C_FUNC_ENABLE       0x06
#define F32C_FUNC_ACCEL        0x07

/* ═══════════════════════════════════════════════════════════════════════════
 *  公开接口
 * ═══════════════════════════════════════════════════════════════════════════ */

/** 初始化 F32C: 对偏航+俯仰两台电机发送 使能 + 速度模式。
 *  应在 uart2_init() 之后调用。调度器启动前后均可 (帧间隔自动适配)。 */
void f32c_init(void);

/** 使能指定地址电机 (功能码 06)。 */
void f32c_enable(uint8_t addr);

/** 失能指定地址电机 (功能码 05)。 */
void f32c_disable(uint8_t addr);

/** 设置控制模式 (功能码 00)。如 F32C_MODE_SPEED。 */
void f32c_set_mode(uint8_t addr, uint16_t mode);

/** 速度控制 (功能码 01): 设定目标转速 RPM, 有符号 (负=反转)。
 *  调度器运行时帧间让出 CPU, 启动前 busy wait。 */
void f32c_set_speed_rpm(uint8_t addr, int16_t rpm);

/** 设置加速度 (功能码 07), 单位 转/s²。 */
void f32c_set_accel(uint8_t addr, uint16_t accel);

#endif /* F32C_H */
