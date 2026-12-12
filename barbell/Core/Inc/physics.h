#ifndef PHYSICS_H
#define PHYSICS_H

#include "spi_imu.h"
#include "kalman.h"

#define g 9.80665f

#define IMU_PRINT_LINES 7
#define KALMAN_PRINT_LINES 2
#define PHYSICS_LINES 17

typedef enum {
    LOCKOUT,
    DESCENDING,
    BOTTOM,
    ASCENDING
} set_state_t;

typedef struct {
    /* time */
    uint32_t time;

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
    float v_xl_bias;
    float v_v;
    float v_x;
    float rom;

    /* rep characteristics */
    float force;
    float power;
    float mass;
    uint16_t reps;

    /* state tracking*/
    bool first_call;
    bool racked;
    set_state_t state;
    uint16_t num_samples_still;
} force_xl_t;

void init_force_xl(force_xl_t *xls, float mass);
void update_force_xl(force_xl_t *xls, imu_sample_t *sample, kalman_state_t state[2]);
void force_xl_print(force_xl_t *xls);

#endif