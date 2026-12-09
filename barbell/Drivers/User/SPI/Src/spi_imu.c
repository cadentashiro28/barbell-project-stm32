#include "spi_driver.h"
#include "stm32h7xx.h"
#include "stm32h7xx_hal_def.h"
#include <math.h>
#include <stdio.h>
#include "spi_imu.h"
#include <stdint.h>

#define IMU_PRINT_LINES 7
#define KALMAN_PRINT_LINES 2
#define PHYSICS_LINES 10

// LSM6DS3 (IMU)
// https://content.arduino.cc/assets/st_imu_lsm6ds3_datasheet.pdf#%5B%7B%22num%22%3A100%2C%22gen%22%3A0%7D%2C%7B%22name%22%3A%22XYZ%22%7D%2C118%2C751%2Cnull%5D

#define WHO_AM_I_REG 0x0F
#define WHO_AM_I_EXPECTED 0x69

#define REG_STATUS 0x1E
#define STATUS_GYRO_SHIFT 1
#define STATUS_XL_SHIFT 0

#define REG_CTRL3_C 0x12
#define BDU_SHIFT 6

#define REG_FIFO_CTRL1 0x06
#define FIFO_TH_L 0x00

#define REG_FIFO_CTRL2 0x07
#define FIFO_CTRL2_MASK 0b11001111
#define TIMER_PEDO_FIFO_EN_SHIFT 7

#define FIFO_TH_H_MASK 0b10001111
#define FIFO_TH_H 0x00

#define REG_FIFO_CTRL3 0x08
#define FIFO_CTRL3_MASK 0b00111111

#define DEC_FIFO_GYRO_SHIFT 3
#define DEC_FIFO_GYRO_MASK (0b111 << DEC_FIFO_GYRO_SHIFT)
#define DEC_FIFO_GYRO 0x00

#define DEC_FIFO_XL_MASK 0b111
#define DEC_FIFO_XL 0x00

#define REG_FIFO_CTRL5 0x0A

#define ODR_FIFO_SHIFT 3
#define ODR_FIFO_MASK (0b1111 << ODR_FIFO_SHIFT)
#define ODR_FIFO 0x00

#define FIFO_MODE_MASK 0b111
#define FIFO_MODE 0x00

#define REG_FIFO_STATUS1 0x3A
#define DIF_FIFO_L_MASK 0b11111111

#define REG_FIFO_STATUS2 0x3B
#define FTH_SHIFT 7
#define FIFO_OVER_RUN_SHIFT 6
#define FIFO_FULL_SHIFT 5
#define FIFO_EMPTY_SHIFT 4
#define DIF_FIFO_H_MASK 0b1111

#define REG_FIFO_STATUS3 0x3C

#define REG_FIFO_STATUS4 0x3D
#define FIFO_PATTERN_H_MASK 0b11

#define REG_FIFO_DATA_OUT_L 0x3E
#define REG_FIFO_DATA_OUT_H 0x3F

#define REG_FIFO_CTRL4 0x09
#define DEC_FIFO_DS4_SHIFT 3
#define DEC_FIFO_DS4_MASK (0b111 << DEC_FIFO_DS4_SHIFT)

#define REG_INT1_CTRL 0x0D
#define INT1_FTH_SHIFT 3

#define REG_CTRL1_XL 0x10
#define ODR_XL_SHIFT 4
#define ODR_XL_MASK (0b1111 << ODR_XL_SHIFT)
#define ODR_XL 0x00

#define FS_XL_SHIFT 2
#define FS_XL_MASK (0b11 << FS_XL_SHIFT)
#define FS_XL 0x00

#define BW_XL_MASK 0b11
#define BW_XL 0x00

#define REG_CTRL2_G 0x11
#define ODR_G_SHIFT 4
#define ODR_G_MASK (0b1111 << ODR_G_SHIFT)
#define FS_G_SHIFT 2
#define FS_G_MASK (0b11 << FS_G_SHIFT)

#define SW_RESET_SHIFT 0
#define IF_INC_SHIFT 2

#define REG_CTRL4_C 0x13
#define I2C_DISABLE_SHIFT 2
#define XL_BW_SCAL_ODR_SHIFT 7

#define REG_READINGS_START 0x22

#define IMU_RESET_TIMEOUT_MS 10

#define REG_TAP_CFG 0x58
#define TIMER_EN_SHIFT 7
#define TIMER_EN_MASK (1 << TIMER_EN_SHIFT)

#define REG_WAKE_UP_DUR 0x5C
#define TIMER_HR_SHIFT 4
#define TIMER_HR_MASK (1 << TIMER_HR_SHIFT)

#define REG_TIMESTAMP2_REG 0x42
#define TIMESTAMP_RESTART 0xAA

#define CHECK(x) do { HAL_StatusTypeDef _s = (x); if (_s != HAL_OK) return _s; } while (0)

static spi_device_t *dma_dev;
static volatile bool dma_done, dma_error;


static HAL_StatusTypeDef imu_verify_reg(spi_device_t *dev, uint8_t address, uint8_t mask, uint8_t expected) {
    uint8_t val;
    CHECK(spi_read_reg(dev, address, &val));
    if ((val & mask) != (expected & mask)) {
        printf("IMU verify failed: reg 0x%02X = 0x%02X, expected 0x%02X (mask 0x%02X)\r\n",
               address, val, expected, mask);
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef imu_init(spi_device_t *dev, const imu_config_t *cfg) {
    uint8_t val;

    // 1. Identity check
    CHECK(spi_read_reg(dev, WHO_AM_I_REG, &val));
    if (val != WHO_AM_I_EXPECTED) {
        printf("IMU WHO_AM_I = 0x%02X, expected 0x%02X\r\n", val, WHO_AM_I_EXPECTED);
        return HAL_ERROR;
    }

    // 2. Software reset
    CHECK(spi_update_reg(dev, REG_CTRL3_C, 1 << SW_RESET_SHIFT, 1 << SW_RESET_SHIFT));
    uint32_t start = HAL_GetTick();
    do {
        if (HAL_GetTick() - start > IMU_RESET_TIMEOUT_MS) return HAL_TIMEOUT;
        CHECK(spi_read_reg(dev, REG_CTRL3_C, &val));
    } while (val & (1 << SW_RESET_SHIFT));

    // 3. Block data update and address auto-increment (for burst reads)
    uint8_t ctrl3_bits = (1 << BDU_SHIFT) | (1 << IF_INC_SHIFT);
    CHECK(spi_update_reg(dev, REG_CTRL3_C, ctrl3_bits, ctrl3_bits));

    // 4. Disable I2C block (we're SPI only) and honor BW_XL from the config
    uint8_t ctrl4_bits = (1 << I2C_DISABLE_SHIFT) | (1 << XL_BW_SCAL_ODR_SHIFT);
    CHECK(spi_update_reg(dev, REG_CTRL4_C, ctrl4_bits, ctrl4_bits));

    // 5. Accelerometer
    uint8_t ctrl1_xl = ((cfg->xl_odr << ODR_XL_SHIFT) & ODR_XL_MASK)
                     | ((cfg->xl_fs  << FS_XL_SHIFT)  & FS_XL_MASK)
                     | (cfg->xl_bw & BW_XL_MASK);
    CHECK(spi_write_reg(dev, REG_CTRL1_XL, ctrl1_xl));

    // 6. Gyroscope
    uint8_t ctrl2_g = ((cfg->g_odr << ODR_G_SHIFT) & ODR_G_MASK)
                    | ((cfg->g_fs  << FS_G_SHIFT)  & FS_G_MASK);
    CHECK(spi_write_reg(dev, REG_CTRL2_G, ctrl2_g));

    // 7. Read everything back
    CHECK(imu_verify_reg(dev, REG_CTRL3_C,  ctrl3_bits, ctrl3_bits));
    CHECK(imu_verify_reg(dev, REG_CTRL4_C,  ctrl4_bits, ctrl4_bits));
    CHECK(imu_verify_reg(dev, REG_CTRL1_XL, 0xFF, ctrl1_xl));
    CHECK(imu_verify_reg(dev, REG_CTRL2_G,  0xFF, ctrl2_g));

    // 8. FIFO
    CHECK(spi_write_reg(dev, REG_FIFO_CTRL5, IMU_FIFO_BYPASS));

    // Word Threshold (FIFO)
    CHECK(spi_write_reg(dev, REG_FIFO_CTRL1, cfg->fifo_threshold & 0xFF));
    CHECK(spi_update_reg(dev, REG_FIFO_CTRL2, FIFO_TH_H_MASK, 
        ((cfg->fifo_threshold >> 8) | (1 << TIMER_PEDO_FIFO_EN_SHIFT)) & FIFO_TH_H_MASK));

    // Decimation
    uint8_t ctrl3 = (0x1 << DEC_FIFO_GYRO_SHIFT) | 0x1; // GYRO + ACCEL DECIMATION (NONE) 
    CHECK(spi_write_reg(dev, REG_FIFO_CTRL3, ctrl3));

    uint8_t ctrl4 = (0x1 << DEC_FIFO_DS4_SHIFT); // TIMESTAMP DECIMATION (NONE)
    CHECK(spi_write_reg(dev, REG_FIFO_CTRL4, ctrl4));


    // FIFO ODR and Mode
    uint8_t ctrl5 = ((cfg->fifo_odr << ODR_FIFO_SHIFT) & ODR_FIFO_MASK)
                | (cfg->fifo_mode & FIFO_MODE_MASK);
    CHECK(spi_write_reg(dev, REG_FIFO_CTRL5, ctrl5));

    CHECK(imu_verify_reg(dev, REG_FIFO_CTRL3, FIFO_CTRL3_MASK, ctrl3));
    CHECK(imu_verify_reg(dev, REG_FIFO_CTRL5, 0x7F, ctrl5));

    // Timestamp
    uint8_t tap_cfg = (1 << TIMER_EN_SHIFT);
    CHECK(spi_update_reg(dev, REG_TAP_CFG, TIMER_EN_MASK, tap_cfg));

    uint8_t wake_up_dur = (1 << TIMER_HR_SHIFT); // 25 microseconds per LSB
    CHECK(spi_update_reg(dev, REG_WAKE_UP_DUR, TIMER_HR_MASK, wake_up_dur));

    CHECK(spi_write_reg(dev, REG_TIMESTAMP2_REG, TIMESTAMP_RESTART));

    // 9. Set Interrupt pin
    uint8_t int1 = (1 << INT1_FTH_SHIFT);
    CHECK(spi_update_reg(dev, REG_INT1_CTRL, int1, int1));
    return HAL_OK;
}

HAL_StatusTypeDef imu_who_am_i_test(spi_device_t *dev) {
    uint8_t rx;
    HAL_StatusTypeDef err = spi_read_reg(dev, WHO_AM_I_REG, &rx);
    if (rx == WHO_AM_I_EXPECTED) {
        printf("Passed WHO_AM_I\r\n");
    } else {
        printf("FAILED WHO_AM_I\r\n");
    }
    return err;
}

// REFERENCE POLLING READ 
HAL_StatusTypeDef imu_read_raw(spi_device_t *dev, imu_sample_t *imu_sample) {
    uint8_t status;
    do {
        spi_read_reg(dev, REG_STATUS, &status);
    } while (read_bit_shift(status, STATUS_XL_SHIFT) == 0 ||
             read_bit_shift(status, STATUS_GYRO_SHIFT) == 0);
    uint8_t data[12];
    CHECK(spi_read_burst(dev, REG_READINGS_START, data, 12));

    imu_sample->imu_gyro[0] = (data[1] << 8) | data[0];
    imu_sample->imu_gyro[1] = (data[3] << 8) | data[2];
    imu_sample->imu_gyro[2] = (data[5] << 8) | data[4];
    imu_sample->imu_xl[0] =   (data[7] << 8) | data[6];
    imu_sample->imu_xl[1] =   (data[9] << 8) | data[8];
    imu_sample->imu_xl[2] =   (data[11] << 8) | data[10];
    return HAL_OK;
}

HAL_StatusTypeDef imu_fifo_read(spi_device_t *dev, imu_sample_t *imu_sample,
                                uint16_t max_samples, uint16_t *samples_read) {
    uint8_t status[4];
    *samples_read = 0;
    CHECK(spi_read_burst(dev, REG_FIFO_STATUS1, status, 4));
    uint16_t words = ((status[1] & DIF_FIFO_H_MASK) << 8) | status[0];
    if (status[1] & (1 << FIFO_OVER_RUN_SHIFT)) {
        words = 4096;
    }
    uint16_t pattern = ((status[3] & FIFO_PATTERN_H_MASK) << 8 | status[2]);
    if (status[1] & (1 << FIFO_OVER_RUN_SHIFT)) {
        printf("FIFO overrun \r\n");
    }

    while (pattern != 0 && words > 0) {
        uint8_t skip[2];
        CHECK(spi_read_burst(dev, REG_FIFO_DATA_OUT_L, skip, 2));
        pattern = (pattern + 1) % FIFO_WORDS_PER_SAMPLE;
        words--;
    }

    uint16_t num_samples = words / FIFO_WORDS_PER_SAMPLE;
    if (num_samples > max_samples) {
        num_samples = max_samples;
    }

    for (int i = 0; i < num_samples; i++) {
        uint8_t data[FIFO_WORDS_PER_SAMPLE * 2];
        CHECK(spi_read_burst(dev, REG_FIFO_DATA_OUT_L, data, FIFO_WORDS_PER_SAMPLE * 2));
        imu_sample[i].imu_gyro[0] = (data[1] << 8) | data[0];
        imu_sample[i].imu_gyro[1] = (data[3] << 8) | data[2];
        imu_sample[i].imu_gyro[2] = (data[5] << 8) | data[4];
        imu_sample[i].imu_xl[0] =   (data[7] << 8) | data[6];
        imu_sample[i].imu_xl[1] =   (data[9] << 8) | data[8];
        imu_sample[i].imu_xl[2] =   (data[11] << 8) | data[10];
        imu_sample[i].imu_timestamp = (data[13] << 16) | (data[12] << 8) | data[15];
    }
    *samples_read += num_samples;
    return HAL_OK;
}

HAL_StatusTypeDef imu_dma_start(spi_device_t *dev, uint8_t *pRxData, uint16_t *samples_read) {
    if (dev->hspi->State != HAL_SPI_STATE_READY) return HAL_BUSY;

    uint8_t status[4];
    *samples_read = 0;
    CHECK(spi_read_burst(dev, REG_FIFO_STATUS1, status, 4));
    uint16_t words = ((status[1] & DIF_FIFO_H_MASK) << 8) | status[0];
    if (status[1] & (1 << FIFO_OVER_RUN_SHIFT)) {
        words = 4096;
    }
    uint16_t pattern = ((status[3] & FIFO_PATTERN_H_MASK) << 8 | status[2]);
    if (status[1] & (1 << FIFO_OVER_RUN_SHIFT)) {
        printf("FIFO overrun \r\n");
    }

    while (pattern != 0 && words > 0) {
        uint8_t skip[2];
        CHECK(spi_read_burst(dev, REG_FIFO_DATA_OUT_L, skip, 2));
        pattern = (pattern + 1) % FIFO_WORDS_PER_SAMPLE;
        words--;
    }

    uint16_t num_samples = words / FIFO_WORDS_PER_SAMPLE;
    if (num_samples > IMU_DMA_MAX_SAMPLES) num_samples = IMU_DMA_MAX_SAMPLES;
    if (num_samples == 0) return HAL_ERROR;

    const static uint8_t pTxData[IMU_DMA_LEN] = {REG_FIFO_DATA_OUT_L | (1 << 7)};
    dma_dev = dev;
    dma_done = false;
    cs_assert(dev);
    HAL_StatusTypeDef err = HAL_SPI_TransmitReceive_DMA(dev->hspi, pTxData, pRxData, 2 * (num_samples * FIFO_WORDS_PER_SAMPLE) + 1);
    if (err != HAL_OK) cs_deassert(dev);
    *samples_read = num_samples;
    return err;
}

imu_dma_result_t imu_dma_poll(void) {
    if (dma_done)  { dma_done = false;  return IMU_DMA_DONE; }
    if (dma_error) { dma_error = false; return IMU_DMA_ERROR; }
    return IMU_DMA_PENDING;
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (dma_dev && hspi == dma_dev->hspi) {
        cs_deassert(dma_dev);
        dma_done = true;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
    if (dma_dev && hspi == dma_dev->hspi) {
        cs_deassert(dma_dev);
        dma_error = true;
    }
}

float imu_xl_angle(imu_sample_t *imu_sample, uint8_t axis) {
    float x = imu_sample->imu_xl[0];
    float y = imu_sample->imu_xl[1];
    float z = imu_sample->imu_xl[2];
    if (axis == 0) {
        return atan2f(y, sqrtf(x*x + z*z)) * 180.0f / M_PI;
    } else if (axis == 1) {
        return atan2f(-x, sqrtf(y*y + z*z)) * 180.0f / M_PI;
    }
    return 0.0f;
}

void imu_print_sample(imu_sample_t *imu_sample) {
    static bool first_call = true;

    if (!first_call) {
        printf("\033[%dA", IMU_PRINT_LINES + KALMAN_PRINT_LINES + PHYSICS_LINES);
    }
    first_call = false;

    // \033[K clears from the cursor to the end of the line
    printf("\033[KGyro X: %8.2f d/s\r\n", imu_sample->imu_gyro[0] * GYRO_SF);
    printf("\033[KGyro Y: %8.2f d/s\r\n", imu_sample->imu_gyro[1] * GYRO_SF);
    printf("\033[KGyro Z: %8.2f d/s\r\n", imu_sample->imu_gyro[2] * GYRO_SF);
    printf("\033[KAcceleration X: %8.2f m/s^2\r\n", imu_sample->imu_xl[0] * XL_SF);
    printf("\033[KAcceleration Y: %8.2f m/s^2\r\n", imu_sample->imu_xl[1] * XL_SF);
    printf("\033[KAcceleration Z: %8.2f m/s^2\r\n", imu_sample->imu_xl[2] * XL_SF);
    printf("\033[KTimestamp: %.2f s\r\n",
           imu_sample->imu_timestamp * MICROSECONDS_PER_LSB / 1000000.0f);
}

void imu_parse_sample (uint8_t *imu_dma_rx, imu_sample_t *s) {
    s->imu_gyro[0] =    (imu_dma_rx[1] << 8)    |  imu_dma_rx[0];
    s->imu_gyro[1] =    (imu_dma_rx[3] << 8)    |  imu_dma_rx[2];
    s->imu_gyro[2] =    (imu_dma_rx[5] << 8)    |  imu_dma_rx[4];
    s->imu_xl[0] =      (imu_dma_rx[7] << 8)    |  imu_dma_rx[6];
    s->imu_xl[1] =      (imu_dma_rx[9] << 8)    |  imu_dma_rx[8];
    s->imu_xl[2] =      (imu_dma_rx[11] << 8)   |  imu_dma_rx[10];
    s->imu_timestamp =  (imu_dma_rx[13] << 16)  | (imu_dma_rx[12] << 8) | imu_dma_rx[15];
}

