#include "kalman.h"
#include "spi_imu.h"
#include "stdio.h"

void kalman_init(kalman_state_t* state, imu_sample_t *sample, uint8_t axis) {
    state->theta = imu_xl_angle(sample, axis);
    state->bias = 0.0f;
    state->time = sample->imu_timestamp;
    state->Q_theta = 0.001f;
    state->Q_bias = 0.0001f;
    state->R = 0.05f;
    state->P00 = 1.00f;
    state->P01 = .00f;
    state->P10 = .00f;
    state->P11 = .001f;
}

void kalman_predict(kalman_state_t *state, imu_sample_t *sample, uint8_t axis) {
    uint32_t now = sample->imu_timestamp;
    uint32_t prev = state->time;
    float dt = ((now - prev) & 0xFFFFFF) * (MICROSECONDS_PER_LSB * 1e-6f);
    state->time = now;
    float p00 = state->P00;
    float p01 = state->P01;
    float p10 = state->P10;
    float p11 = state->P11;
    state->P00 = p11 * dt * dt - 2 * p01 * dt + p00 + state->Q_theta;
    state->P01 = p01 - p11 * dt;
    state->P10 = p10 - p11 * dt;
    state->P11 = p11 + state->Q_bias;
    state->theta = state->theta + (sample->imu_gyro[axis] * GYRO_SF - state->bias) * dt;
}

void kalman_update(kalman_state_t *state, imu_sample_t *sample, uint8_t axis) {
    float S = state->P00 + state->R;
    float K0 = state->P00 / S;
    float K1 = state->P01 / S;
    float y = imu_xl_angle(sample, axis) - state->theta;
    state->theta = state->theta + K0 * y;
    state->bias = state->bias + K1 * y;
    float p01 = state->P01;
    float p00 = state->P00;
    state->P00 = state->P00 * (1 - K0);
    state->P01 = state->P01 * (1 - K0);
    state->P10 = state->P10 - p00 * K1;
    state->P11 = state->P11 - p01 * K1;
}

void kalman_print_state(kalman_state_t state[2]) {
    printf("\033[KX: %8.2f degrees, %8.2f bias\r\n", state[0].theta, state[0].bias);
    printf("\033[KY: %8.2f degrees, %8.2f bias\r\n", state[1].theta, state[1].bias);
}