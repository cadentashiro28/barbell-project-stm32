#include "physics.h"
#include <stdio.h>
#include <math.h>

#define g 9.80665f

const float d2r = (float)M_PI / 180.0f;

void update_force_xl(force_xl_t *xls, imu_sample_t *sample, kalman_state_t state[2]) {
    float s_roll  = sinf(state[0].theta * d2r);
    float s_pitch = sinf(state[1].theta * d2r);
    float gz2 = 1.0f - s_roll * s_roll - s_pitch * s_pitch;
    float gz  = g * sqrtf(gz2 > 0.0f ? gz2 : 0.0f);

    xls->x_xl = sample->imu_xl[0] * XL_SF + g * s_pitch;
    xls->y_xl = sample->imu_xl[1] * XL_SF - g * s_roll;
    xls->z_xl = sample->imu_xl[2] * XL_SF - gz;
}

void force_xl_print(force_xl_t *xls) {
    printf("\033[KX: %8.2f m/s^2\r\n", xls->x_xl);
    printf("\033[KY: %8.2f m/s^2\r\n", xls->y_xl);
    printf("\033[KZ: %8.2f m/s^2\r\n", xls->z_xl);
    fflush(stdout);
}