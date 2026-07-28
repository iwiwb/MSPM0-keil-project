/**
 * @file    i2c_bus.h
 * @brief   MSPM0G3507 硬件 I2C0 底层驱动接口 (通用, 不绑定具体从机)
 */
#ifndef _I2C_BUS_H_
#define _I2C_BUS_H_

#include <stdint.h>

void i2c0_init(void);
void i2c0_sda_unlock(void);

int i2c0_write(uint8_t slave_addr, uint8_t reg_addr,
               uint8_t length, uint8_t const *data);
int i2c0_read(uint8_t slave_addr, uint8_t reg_addr,
              uint8_t length, uint8_t *data);

typedef enum {
    I2C0_ASYNC_IDLE = 0,
    I2C0_ASYNC_RX_STARTED,
    I2C0_ASYNC_RX_COMPLETE,
    I2C0_ASYNC_ERROR
} i2c0_async_status_t;

int i2c0_read_async(uint8_t slave_addr, uint8_t reg_addr,
                    uint8_t length, uint8_t *data);
i2c0_async_status_t i2c0_async_get_status(void);
void i2c0_enable_int(void);
void i2c0_irq_handler(void);

#endif /* _I2C_BUS_H_ */