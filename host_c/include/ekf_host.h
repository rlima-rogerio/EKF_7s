#ifndef EKF_HOST_H
#define EKF_HOST_H

typedef struct {
    /* Input time in seconds. */
    double t;

    /* Accelerometer sample in m/s^2, body axes. */
    double ax;
    double ay;
    double az;

    /* Gyroscope sample in rad/s, body axes. */
    double gx;
    double gy;
    double gz;

    /* Magnetometer sample in arbitrary calibrated units, body axes. */
    double mx;
    double my;
    double mz;

    /* GPS/NED velocity sample in m/s. */
    double gps_vn;
    double gps_ve;
    double gps_vd;
} EkfSensorSample;

typedef struct {
    /* Attitude quaternion [q0 q1 q2 q3], scalar first. */
    double q[4];

    /* Estimated gyro bias in rad/s. */
    double gyro_bias[3];

    /* Euler angles in radians, derived from q. */
    double roll;
    double pitch;
    double yaw;

    /* Last processed sample time in seconds. */
    double last_t;

    /* Non-zero after first sample initializes attitude. */
    int initialized;
} EkfHostState;

/*
 * Initializes the host-side attitude estimator state.
 *
 * Inputs:
 *   state - state structure to initialize.
 *
 * Outputs:
 *   state - reset to identity attitude and zero biases.
 *
 * Return:
 *   None.
 */
void ekf_host_init(EkfHostState *state);

/*
 * Processes one sensor sample and updates the host-side attitude estimate.
 *
 * Inputs:
 *   state  - current estimator state.
 *   sample - accelerometer, gyroscope, magnetometer and GPS velocity sample.
 *
 * Outputs:
 *   state - updated quaternion, Euler angles and gyro bias estimate.
 *
 * Return:
 *   None.
 */
void ekf_host_step(EkfHostState *state, const EkfSensorSample *sample);

#endif
