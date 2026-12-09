#ifndef PHYSICS_H
#define PHYSICS_H

#include "spi_imu.h"
#include "kalman.h"

typedef enum {
    LOCKOUT,
    DESCENDING,
    BOTTOM,
    ASCENDING
} set_state_t;

typedef struct {
    /* time */
    uint32_t time;
    uint32_t time_last_rep;

    /* accelerations (a & v from sensor frame) */
    float x_xl;
    float y_xl;
    float z_xl;

    /* velocities */
    float x_v;
    float y_v;
    float z_v;

    /* world frame (vertical measurements) */
    float v_xl;
    float v_v;
    float v_x;


    /* rep characteristics */
    float force;
    float power;
    float mass;
    uint16_t reps;

    /* state tracking*/
    bool first_call;
    bool racked;
    uint8_t state;
    uint16_t num_samples_still;
} force_xl_t;

void init_force_xl(force_xl_t *xls, float mass);
void update_force_xl(force_xl_t *xls, imu_sample_t *sample, kalman_state_t state[2]);
void force_xl_print(force_xl_t *xls);

#endif