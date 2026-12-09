#include "physics.h"
#include <stdio.h>
#include <math.h>

#define g 9.80665f

const float d2r = (float)M_PI / 180.0f;

// mass is kgs
void init_force_xl(force_xl_t *xls, float mass) {
    xls->time = 0;
    xls->x_v = 0.0f;
    xls->x_xl = 0.0f;
    xls->y_v = 0.0f;
    xls->y_xl = 0.0f;
    xls->z_v = 0.0f;
    xls->z_xl = 0.0f;
    xls->mass = mass;
}

void update_force_xl(force_xl_t *xls, imu_sample_t *sample, kalman_state_t state[2]) {
    float s_roll  = sinf(state[0].theta * d2r);
    float s_pitch = sinf(state[1].theta * d2r);
    float gz2 = 1.0f - s_roll * s_roll - s_pitch * s_pitch;
    float gz  = g * sqrtf(gz2 > 0.0f ? gz2 : 0.0f);
    
    float ax = sample->imu_xl[0] * XL_SF + g * s_pitch;
    float ay = sample->imu_xl[1] * XL_SF - g * s_roll;
    float az = sample->imu_xl[2] * XL_SF - gz;
    uint32_t now = sample->imu_timestamp;
    uint32_t prev = xls->time;
    float dt = ((now - prev) & 0xFFFFFF) * (MICROSECONDS_PER_LSB * 1e-6f);
    float a_mag = sqrtf(ax * ax + ay * ay + az * az);
    if (a_mag < 0.1f) {
        xls->x_v = 0.0f;
        xls->y_v = 0.0f;
        xls->z_v = 0.0f;
    } else {
        xls->x_v += 0.5f * dt * (ax + xls->x_xl);
        xls->y_v += 0.5f * dt * (ay + xls->y_xl);
        xls->z_v += 0.5f * dt * (az + xls->z_xl);
    }
    xls->x_xl = ax;
    xls->y_xl = ay;
    xls->z_xl = az;

    xls->force = a_mag * xls->mass;
    xls->power = xls->force * sqrtf(xls->x_v * xls->x_v + xls->y_v * xls->y_v + xls->z_v * xls->z_v);
    xls->time = now;
}

void force_xl_print(force_xl_t *xls) {
    printf("\033[KX: %8.2f m/s^2\r\n", xls->x_xl);
    printf("\033[KY: %8.2f m/s^2\r\n", xls->y_xl);
    printf("\033[KZ: %8.2f m/s^2\r\n", xls->z_xl);
    printf("\033[KX: %8.2f m/s\r\n", xls->x_v);
    printf("\033[KY: %8.2f m/s\r\n", xls->y_v);
    printf("\033[KZ: %8.2f m/s\r\n", xls->z_v);
    printf("\033[KF: %8.2f N\r\n", xls->force);
    printf("\033[KP: %8.2f J\r\n", xls->power);
    fflush(stdout);
}