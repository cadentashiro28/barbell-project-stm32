#ifndef SPI_IMU_H
#define SPI_IMU_H

#include "spi_driver.h"
#include <stdbool.h>

#define XL_SF (.000488f * 9.80665f)
#define GYRO_SF .070f
#define MICROSECONDS_PER_LSB 25.0f
#define FIFO_WORDS_PER_SAMPLE 9 // 16-bit axes
#define IMU_SAMPLE_BYTES     (FIFO_WORDS_PER_SAMPLE * 2)
#define IMU_DMA_MAX_SAMPLES  32
#define IMU_DMA_LEN          (IMU_SAMPLE_BYTES * IMU_DMA_MAX_SAMPLES + 1)


// Enum values are the raw register codes from the LSM6DS3 datasheet,
// so they can be shifted straight into place.

// CTRL1_XL ODR_XL / CTRL2_G ODR_G (Table 47 / Table 51)
// Gyro tops out at IMU_ODR_1K66HZ.
typedef enum {
    IMU_ODR_OFF    = 0x0,
    IMU_ODR_12HZ5  = 0x1,
    IMU_ODR_26HZ   = 0x2,
    IMU_ODR_52HZ   = 0x3,
    IMU_ODR_104HZ  = 0x4,
    IMU_ODR_208HZ  = 0x5,
    IMU_ODR_416HZ  = 0x6,
    IMU_ODR_833HZ  = 0x7,
    IMU_ODR_1K66HZ = 0x8,
    IMU_ODR_3K33HZ = 0x9,  
    IMU_ODR_6K66HZ = 0xA,  
} imu_odr_t;

// CTRL1_XL FS_XL
typedef enum {
    IMU_XL_FS_2G  = 0x0,
    IMU_XL_FS_16G = 0x1,
    IMU_XL_FS_4G  = 0x2,
    IMU_XL_FS_8G  = 0x3,
} imu_xl_fs_t;

// CTRL1_XL BW_XL anti-aliasing filter
typedef enum {
    IMU_XL_BW_400HZ = 0x0,
    IMU_XL_BW_200HZ = 0x1,
    IMU_XL_BW_100HZ = 0x2,
    IMU_XL_BW_50HZ  = 0x3,
} imu_xl_bw_t;

// CTRL2_G FS_G
typedef enum {
    IMU_G_FS_250DPS  = 0x0,
    IMU_G_FS_500DPS  = 0x1,
    IMU_G_FS_1000DPS = 0x2,
    IMU_G_FS_2000DPS = 0x3,
} imu_g_fs_t;

// FIFO_CTRL5 FIFO_MODE
typedef enum {
    IMU_FIFO_BYPASS     = 0x0,
    IMU_FIFO_FIFO       = 0x1,  // stops when full
    IMU_FIFO_CONTINUOUS = 0x6,  // overwrites oldest when full
} imu_fifo_mode_t;


typedef struct {
    imu_odr_t        xl_odr;
    imu_xl_fs_t      xl_fs;
    imu_xl_bw_t      xl_bw;
    imu_odr_t        g_odr;
    imu_g_fs_t       g_fs;
    imu_odr_t        fifo_odr;      
    imu_fifo_mode_t  fifo_mode;
    uint16_t         fifo_threshold;
} imu_config_t;



typedef struct {
    int16_t imu_xl[3];
    int16_t imu_gyro[3];
    int32_t imu_timestamp;
} imu_sample_t;

typedef enum { IMU_DMA_PENDING, IMU_DMA_DONE, IMU_DMA_ERROR } imu_dma_result_t;

HAL_StatusTypeDef imu_who_am_i_test(spi_device_t *dev);
HAL_StatusTypeDef imu_init(spi_device_t *dev, const imu_config_t *cfg);
HAL_StatusTypeDef imu_read_raw(spi_device_t *dev, imu_sample_t *imu_sample);
HAL_StatusTypeDef imu_fifo_read(spi_device_t *dev, imu_sample_t *imu_sample,
                                uint16_t max_samples, uint16_t *n_read);
HAL_StatusTypeDef imu_dma_start(spi_device_t *dev, uint8_t *pRxData, uint16_t *samples_read);
void imu_parse_sample (uint8_t *imu_dma_rx, imu_sample_t *s);
void imu_print_sample(imu_sample_t *imu_sample);
imu_dma_result_t imu_dma_poll(void);

float imu_xl_angle(imu_sample_t *imu_sample, uint8_t axis);


#endif
