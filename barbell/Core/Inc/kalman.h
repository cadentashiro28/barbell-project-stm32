#ifndef KALMAN_H
#define KALMAN_H

#include <stdint.h>
#include "spi_imu.h"


typedef struct {
    float theta;
    float bias;
    uint32_t time;
    float P00;
    float P01;
    float P10;
    float P11; 
    float Q_theta;
    float Q_bias;
    float R;
} kalman_state_t;

void kalman_init(kalman_state_t* state, imu_sample_t *sample, uint8_t axis);
void kalman_predict(kalman_state_t *state, imu_sample_t *sample, uint8_t axis);
void kalman_update(kalman_state_t *state, imu_sample_t *sample, uint8_t axis);
void kalman_print_state(kalman_state_t state[2]);

#endif