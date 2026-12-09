#include "physics.h"
#include "spi_imu.h"
#include <stdio.h>
#include <math.h>

#define g 9.80665f
#define MINIMUM_ROM 2.0f // cm for now because of working space

#define PHYSICS_LINES 12
const float d2r = (float)M_PI / 180.0f;

// mass is kgs
void init_force_xl(force_xl_t *xls, float mass) {
    xls->time =     0;
    xls->x_v =      0.0f;
    xls->x_xl =     0.0f;
    xls->y_v =      0.0f;
    xls->y_xl =     0.0f;
    xls->z_v =      0.0f;
    xls->z_xl =     0.0f;

    xls->v_xl =     0.0f;
    xls->v_v =      0.0f;
    xls->v_x =      0.0f;
    xls->rom =      0.0f;

    xls->mass =     mass;
    xls->first_call = true;
    xls->racked =   true;
    xls->reps =     0;
    xls->state =    LOCKOUT;
    xls->num_samples_still = 0;
}

void update_force_xl(force_xl_t *xls, imu_sample_t *sample, kalman_state_t state[2]) {
    /* Angle calculations */
    float s_roll  = sinf(state[0].theta * d2r);
    float s_pitch = sinf(state[1].theta * d2r);
    float gz2 = 1.0f - s_roll * s_roll - s_pitch * s_pitch;
    float s_z  = g * sqrtf(gz2 > 0.0f ? gz2 : 0.0f);
    
    /* Unnormalized values */
    float ax = sample->imu_xl[0] * XL_SF;
    float ay = sample->imu_xl[1] * XL_SF;
    float az = sample->imu_xl[2] * XL_SF;
    float gx = sample->imu_gyro[0] * GYRO_SF; 
    float gy = sample->imu_gyro[1] * GYRO_SF;
    float gz = sample->imu_gyro[2] * GYRO_SF;
    /* Normalized accelerations */
    float ax_n = sample->imu_xl[0] * XL_SF + g * s_pitch;
    float ay_n = sample->imu_xl[1] * XL_SF - g * s_roll;
    float az_n = sample->imu_xl[2] * XL_SF - s_z;

    /* World frame z */
    float ux = -s_pitch, uy = s_roll, uz = s_z / g;            
    float va = (ax*ux + ay*uy + az*uz) - g;            

    /* Timestamp */
    uint32_t now = sample->imu_timestamp;
    uint32_t prev = xls->time;
    float dt = ((now - prev) & 0xFFFFFF) * (MICROSECONDS_PER_LSB * 1e-6f);

    /* Block integration during first sample */
    if (xls->first_call) {
        xls->first_call = false;
        xls->time = now;
        xls->x_xl = ax_n; xls->y_xl = ay_n; xls->z_xl = az_n;
        xls->v_xl = va;
        return;
    }

    /* physics characteristics*/
    float a_mag = sqrtf(ax_n * ax_n + ay_n * ay_n + az_n * az_n);
    float g_mag = sqrtf(gx * gx + gy * gy + gz * gz);

    xls->x_v += 0.5f * dt * (ax_n + xls->x_xl);
    xls->y_v += 0.5f * dt * (ay_n + xls->y_xl);
    xls->z_v += 0.5f * dt * (az_n + xls->z_xl);

    float vv = xls->v_v;
    xls->v_v += 0.5f * dt * (va + xls->v_xl); 
    xls->v_x += 0.5f * dt * (vv + xls->v_v);

    /* Update bar path state*/
    switch(xls->state) {
        case LOCKOUT:
            if (va < 0 && xls->v_v < 0) {
                xls->state = DESCENDING;
                xls->v_x = 0.0f;
            }
            break;
        
        case DESCENDING:
            if (va > 0 && xls->v_v < 0) {
                xls->state = BOTTOM;
            }
            break;
        
        case BOTTOM:
            if (xls->v_v > 0) {
                xls->state = ASCENDING;
                xls->rom = -xls->v_x;
            }
            break;
        
        case ASCENDING:
            if (va < 0 && xls->num_samples_still > 50) {
                xls->state = LOCKOUT;
                if (xls->rom > MINIMUM_ROM / 100) {
                    xls->reps++;
                }
            }
            break;
    }

    /* ZVR*/
    if (a_mag < 0.2f && g_mag < 10.0f) {
        if (xls->num_samples_still < UINT16_MAX) xls->num_samples_still++;
        if (xls->num_samples_still > 50) {
            xls->x_v = 0.0f;
            xls->y_v = 0.0f;
            xls->z_v = 0.0f;

            xls->v_v = 0.0f;
            xls->v_x = 0.0f;
        }
    } else {
        xls->num_samples_still = 0;
        xls->racked = false;
    }

    /* Save updated state */
    xls->x_xl = ax_n;
    xls->y_xl = ay_n;
    xls->z_xl = az_n;

    xls->v_xl = va;

    xls->force = (va + g) * xls->mass;
    xls->power = xls->force * xls->v_v;
    xls->time = now;
}

void force_xl_print(force_xl_t *xls) {
    static bool first_call = true;
    if (!first_call) {
        printf("\033[%dA", PHYSICS_LINES);
    }
    first_call = false;
    printf("\033[KX: %8.2f m/s^2\r\n", xls->x_xl);
    printf("\033[KY: %8.2f m/s^2\r\n", xls->y_xl);
    printf("\033[KZ: %8.2f m/s^2\r\n", xls->z_xl);
    printf("\033[KX: %8.2f m/s\r\n", xls->x_v);
    printf("\033[KY: %8.2f m/s\r\n", xls->y_v);
    printf("\033[KZ: %8.2f m/s\r\n", xls->z_v);
    printf("\033[KF: %8.2f N\r\n", xls->force);
    printf("\033[KP: %8.2f W\r\n", xls->power);
    printf("\033[KR: %d reps\r\n", xls->reps);
    printf("\033[KV: %8.2f m/s^2\r\n", xls->v_xl);
    printf("\033[KV: %8.2f m/s\r\n", xls->v_v);
    printf("\033[KV: %f cm displacement\r\n", xls->v_x * 100);
    fflush(stdout);
}