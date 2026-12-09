#ifndef PHYSICS_H
#define PHYSICS_H

#include "spi_imu.h"
#include "kalman.h"

typedef struct {
    uint32_t time;
    uint32_t last_rep;

    float x_xl;
    float y_xl;
    float z_xl;

    float x_v;
    float y_v;
    float z_v;

    bool racked;

    float force;
    float power;

    float mass;

    uint16_t reps;
    uint8_t state;
} force_xl_t;

void init_force_xl(force_xl_t *xls, float mass);
void update_force_xl(force_xl_t *xls, imu_sample_t *sample, kalman_state_t state[2]);
void force_xl_print(force_xl_t *xls);

#endif