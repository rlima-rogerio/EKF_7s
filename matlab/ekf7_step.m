function state = ekf7_step(state, sample)
%EKF7_STEP Run one prediction/correction cycle of the seven-state EKF.
%
% Inputs:
%   state - EKF state from ekf7_init() or the previous ekf7_step().
%   sample - structure with t, ax, ay, az, gx, gy, gz, mx, my and mz.
%
% Outputs:
%   state - updated EKF state.
%
% Return:
%   state - updated state with quaternion, gyro bias, covariance and Euler angles.

cfg = state.cfg;
dt = sample.t - state.t;
if dt < cfg.min_dt || dt > cfg.max_dt
    dt = cfg.dt_default;
end

[state, F, L] = predict_state(state, sample, dt);
state.P = F * state.P * F.' + L * state.Q * L.';
state.P = 0.5 * (state.P + state.P.');

[y, R] = measurement_from_sample(sample, state);
h = measurement_from_state(state.q);
H = measurement_jacobian(state.q);

innovation = y - h;
innovation(1:3) = wrap_pi(innovation(1:3));

S = H * state.P * H.' + R;
K = state.P * H.' / S;
dx = K * innovation(:);

state.q = quat_normalize(state.q + dx(1:4).');
state.bias = state.bias + dx(5:7).';

I = eye(7);
state.P = (I - K * H) * state.P * (I - K * H).' + K * R * K.';
state.P = 0.5 * (state.P + state.P.');

state.euler = quat_to_euler321(state.q);
state.t = sample.t;
end

function [state, F, L] = predict_state(state, sample, dt)
q = state.q;
b = state.bias;
gyro = [sample.gx sample.gy sample.gz];
omega = gyro - b;

qdot = 0.5 * quat_omega_matrix(q) * omega(:);
state.q = quat_normalize(q + (dt * qdot).');
state.euler = quat_to_euler321(state.q);

F = numerical_state_jacobian(q, b, gyro, dt);

L = zeros(7, 6);
L(1:4, 1:3) = 0.5 * dt * quat_omega_matrix(q);
L(5:7, 4:6) = eye(3) * dt;
end

function F = numerical_state_jacobian(q, b, gyro, dt)
x = [q(:); b(:)];
f0 = predict_vector(x, gyro, dt);
F = eye(7);
eps0 = 1.0e-6;
for k = 1:7
    step = eps0 * max(1, abs(x(k)));
    xp = x;
    xp(k) = xp(k) + step;
    fp = predict_vector(xp, gyro, dt);
    F(:, k) = (fp - f0) / step;
end
end

function xp = predict_vector(x, gyro, dt)
q = quat_normalize(x(1:4).').';
b = x(5:7);
omega = gyro(:) - b;
qdot = 0.5 * quat_omega_matrix(q.') * omega;
qp = quat_normalize((q + dt * qdot).');
xp = [qp(:); b];
end

function [y, R] = measurement_from_sample(sample, state)
roll = atan2(sample.ay, sample.az);
pitch = atan2(-sample.ax, hypot(sample.ay, sample.az));
yaw = yaw_from_mag(sample.mx, sample.my, sample.mz, state.euler(1), state.euler(2));
y = [roll; pitch; yaw; 1.0];
R = state.R;
end

function h = measurement_from_state(q)
eul = quat_to_euler321(q);
h = [eul(:); sum(q .* q)];
end

function H = measurement_jacobian(q)
h0 = measurement_from_state(q);
H = zeros(4, 7);
eps0 = 1.0e-6;
for k = 1:4
    step = eps0 * max(1, abs(q(k)));
    qp = q;
    qp(k) = qp(k) + step;
    hp = measurement_from_state(qp);
    H(:, k) = (hp - h0) / step;
    H(1:3, k) = wrap_pi(H(1:3, k));
end
end

function G = quat_omega_matrix(q)
q0 = q(1); q1 = q(2); q2 = q(3); q3 = q(4);
G = [-q1, -q2, -q3; ...
      q0, -q3,  q2; ...
      q3,  q0, -q1; ...
     -q2,  q1,  q0];
end

function eul = quat_to_euler321(q)
q = quat_normalize(q);
q0 = q(1); q1 = q(2); q2 = q(3); q3 = q(4);
roll = atan2(2*(q0*q1 + q2*q3), q0*q0 - q1*q1 - q2*q2 + q3*q3);
pitch = asin(clamp(2*(q0*q2 - q1*q3), -1, 1));
yaw = atan2(2*(q0*q3 + q1*q2), q0*q0 + q1*q1 - q2*q2 - q3*q3);
eul = [roll pitch yaw];
end

function yaw = yaw_from_mag(mx, my, mz, roll, pitch)
h1 = mx*cos(pitch) + my*sin(roll)*sin(pitch) + mz*cos(roll)*sin(pitch);
h2 = my*cos(roll) - mz*sin(roll);
yaw = atan2(h1, h2);
end

function q = quat_normalize(q)
n = norm(q);
if n <= 0
    q = [1 0 0 0];
else
    q = q ./ n;
end
end

function y = wrap_pi(x)
y = atan2(sin(x), cos(x));
end

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end
