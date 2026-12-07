#ifndef SPI_DRIVER_H
#define SPI_DRIVER_H

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_def.h"

typedef struct {
    SPI_HandleTypeDef *hspi;    
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
} spi_device_t;

void cs_assert(spi_device_t *dev);
void cs_deassert(spi_device_t *dev);
uint8_t read_bit_shift(uint8_t data, uint8_t shift);
HAL_StatusTypeDef spi_read_reg(spi_device_t *dev, uint8_t address, uint8_t *rx_data);
HAL_StatusTypeDef spi_write_reg(spi_device_t *dev, uint8_t address, uint8_t val );
HAL_StatusTypeDef spi_update_reg(spi_device_t *dev, uint8_t address, uint8_t mask, uint8_t val);
HAL_StatusTypeDef spi_read_burst(spi_device_t *dev, uint8_t address, uint8_t *buf, uint16_t len);

#endif
