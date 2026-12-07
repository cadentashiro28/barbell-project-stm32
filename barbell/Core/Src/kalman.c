// // """Your tilt Kalman filter. Fill in predict() and update().

// // State x = [theta, b] (deg, deg/s), as a length-2 numpy array.
// // P is a 2x2 numpy array.

// // You can implement these with matrices (F, B, H) or with the scalar
// // equations you derived. Either is fine; scalar is closer to the C port.
// // """
// // import numpy as np


// // def predict(x, P, u, dt, Q_theta, Q_b):
// //     """Propagate state and covariance one step using gyro reading u [deg/s].

// //     Returns (x_pred, P_pred).
// //     """
// //     P_pred = np.array([[P[1][1] * dt**2 - 2 * P[0][1] * dt + P[0][0] + Q_theta, P[0][1] - P[1][1] * dt],
// //                       [P[0][1] - P[1][1] * dt, P[1][1] + Q_b]])
// //     x_pred = np.array([
// //         x[0] + (u - x[1]) * dt,
// //         x[1]
// //     ])    

// //     return (x_pred, P_pred) 

// // def update(x_pred, P_pred, z, R):
// //     """Correct with accelerometer angle z [deg].

// //     Returns (x_new, P_new, K, y), where K is the 2-element gain and y the innovation.
// //     """
// //     S = P_pred[0][0] + R
// //     K = np.array([P_pred[0][0]/S, P_pred[0][1]/S])
// //     y = z - x_pred[0]
// //     x_new = np.array([
// //         x_pred[0] + K[0] * y,
// //         x_pred[1] + K[1] * y
// //     ])
// //     P_off_diagonal = P_pred[0][1]*(1-K[0])
// //     P_new = np.array([[P_pred[0][0]*(1-K[0]), P_off_diagonal],
// //                      [P_off_diagonal, P_pred[1][1]-P_pred[0][1] * K[1]]])
// //     return (x_new, P_new, K, y)

// #include "kalman.h"
// #include "spi_imu.h"

// void kalman_init(kalman_state_t* state, kalman_config_t* config) {
//     state->theta = imu_xl_angle
// }

// void kalman_predict();

// void kalman_update();

