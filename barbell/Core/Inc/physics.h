#ifndef PHYSICS_H
#define PHYSICS_H

#include "spi_imu.h"
#include "kalman.h"


typedef struct {
    float x_xl;
    float y_xl;
    float z_xl;
} force_xl_t;

void update_force_xl(force_xl_t *xls, imu_sample_t *sample, kalman_state_t state[2]);
void force_xl_print(force_xl_t *xls);

#endif