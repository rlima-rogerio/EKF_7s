#include "ekf_host.h"

#include <math.h>
#include <string.h>

#define EKF_HOST_PI 3.14159265358979323846

static double clamp(double value, double low, double high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static void normalize_quat(double q[4])
{
    double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

    if (n <= 0.0) {
        q[0] = 1.0;
        q[1] = 0.0;
        q[2] = 0.0;
        q[3] = 0.0;
        return;
    }

    q[0] /= n;
    q[1] /= n;
    q[2] /= n;
    q[3] /= n;
}

static void euler_to_quat(double roll, double pitch, double yaw, double q[4])
{
    double cr = cos(0.5 * roll);
    double sr = sin(0.5 * roll);
    double cp = cos(0.5 * pitch);
    double sp = sin(0.5 * pitch);
    double cy = cos(0.5 * yaw);
    double sy = sin(0.5 * yaw);

    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
    normalize_quat(q);
}

static void quat_to_euler(EkfHostState *state)
{
    const double q0 = state->q[0];
    const double q1 = state->q[1];
    const double q2 = state->q[2];
    const double q3 = state->q[3];

    state->roll = atan2(2.0 * (q0 * q1 + q2 * q3),
                        q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
    state->pitch = asin(clamp(2.0 * (q0 * q2 - q1 * q3), -1.0, 1.0));
    state->yaw = atan2(2.0 * (q0 * q3 + q1 * q2),
                       q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3);
}

static double wrap_pi(double angle)
{
    while (angle > EKF_HOST_PI) angle -= 2.0 * EKF_HOST_PI;
    while (angle < -EKF_HOST_PI) angle += 2.0 * EKF_HOST_PI;
    return angle;
}

void ekf_host_init(EkfHostState *state)
{
    memset(state, 0, sizeof(*state));
    state->q[0] = 1.0;
}

void ekf_host_step(EkfHostState *state, const EkfSensorSample *sample)
{
    double dt;
    double wx;
    double wy;
    double wz;
    double q0;
    double q1;
    double q2;
    double q3;
    double roll_acc;
    double pitch_acc;
    double yaw_mag;
    double err[3];
    const double kp = 0.035;
    const double ki = 0.00025;

    if (!state->initialized) {
        roll_acc = atan2(sample->ay, sample->az);
        pitch_acc = atan2(-sample->ax, sqrt(sample->ay * sample->ay + sample->az * sample->az));
        yaw_mag = atan2(-sample->my, sample->mx);
        euler_to_quat(roll_acc, pitch_acc, yaw_mag, state->q);
        quat_to_euler(state);
        state->last_t = sample->t;
        state->initialized = 1;
        return;
    }

    dt = sample->t - state->last_t;
    if (dt <= 0.0 || dt > 1.0) {
        dt = 0.02;
    }
    state->last_t = sample->t;

    quat_to_euler(state);
    roll_acc = atan2(sample->ay, sample->az);
    pitch_acc = atan2(-sample->ax, sqrt(sample->ay * sample->ay + sample->az * sample->az));
    yaw_mag = atan2(-sample->my, sample->mx);

    err[0] = wrap_pi(roll_acc - state->roll);
    err[1] = wrap_pi(pitch_acc - state->pitch);
    err[2] = wrap_pi(yaw_mag - state->yaw);

    state->gyro_bias[0] -= ki * err[0] * dt;
    state->gyro_bias[1] -= ki * err[1] * dt;
    state->gyro_bias[2] -= ki * err[2] * dt;

    wx = sample->gx - state->gyro_bias[0] + kp * err[0];
    wy = sample->gy - state->gyro_bias[1] + kp * err[1];
    wz = sample->gz - state->gyro_bias[2] + kp * err[2];

    q0 = state->q[0];
    q1 = state->q[1];
    q2 = state->q[2];
    q3 = state->q[3];

    state->q[0] += 0.5 * dt * (-q1 * wx - q2 * wy - q3 * wz);
    state->q[1] += 0.5 * dt * ( q0 * wx + q2 * wz - q3 * wy);
    state->q[2] += 0.5 * dt * ( q0 * wy - q1 * wz + q3 * wx);
    state->q[3] += 0.5 * dt * ( q0 * wz + q1 * wy - q2 * wx);
    normalize_quat(state->q);
    quat_to_euler(state);
}
