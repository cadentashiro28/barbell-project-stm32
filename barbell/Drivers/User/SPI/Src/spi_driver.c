#include "spi_driver.h"
#include "stm32h7xx_hal_def.h"
#include "stm32h7xx_hal_gpio.h"
#include "stm32h7xx_hal_spi.h"

#define SPI_TIMEOUT_DEFAULT 100

static void cs_assert(spi_device_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);

}

static void cs_deassert(spi_device_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

static HAL_StatusTypeDef spi_transfer(spi_device_t *dev, uint8_t *tx, uint8_t *rx, uint16_t len) {
    cs_assert(dev);
    HAL_StatusTypeDef err = HAL_SPI_TransmitReceive(dev->hspi, tx, rx,len, SPI_TIMEOUT_DEFAULT);
    cs_deassert(dev);
    return err;
}

uint8_t read_bit_shift(uint8_t data, uint8_t shift) {
    return (data >> shift) && 0x1; 
}

HAL_StatusTypeDef spi_read_reg(spi_device_t *dev, uint8_t address, uint8_t *rx_data) {
    uint8_t tx[2] = {address | (1 << 7), 0};
    uint8_t rx[2] = {0};
    HAL_StatusTypeDef err = spi_transfer(dev, tx, rx, sizeof(tx));
    *rx_data = rx[1];
    return err;
}

HAL_StatusTypeDef spi_write_reg(spi_device_t *dev, uint8_t address, uint8_t val) {
    uint8_t tx[2] = {address & 0x7F, val};
    uint8_t rx[2] = {0};
    HAL_StatusTypeDef err = spi_transfer(dev, tx, rx, sizeof(tx));
    return err;
}

HAL_StatusTypeDef spi_update_reg(spi_device_t *dev, uint8_t address, uint8_t mask, uint8_t val) {
    uint8_t rx;
    HAL_StatusTypeDef err = spi_read_reg(dev, address, &rx);
    if (err != HAL_OK) return err;
    rx = (rx & ~mask) | (val & mask);
    err = spi_write_reg(dev, address, rx);
    return err;
}

HAL_StatusTypeDef spi_read_burst(spi_device_t *dev, uint8_t address, uint8_t *buf, uint16_t len) {
    uint8_t cmd = address | (1 << 7);
    cs_assert(dev);
    HAL_StatusTypeDef err = HAL_SPI_Transmit(dev->hspi, &cmd, 1, SPI_TIMEOUT_DEFAULT);
    if (err == HAL_OK) {
        err = HAL_SPI_Receive(dev->hspi, buf, len, SPI_TIMEOUT_DEFAULT);
    }
    cs_deassert(dev);
    return err;
}


