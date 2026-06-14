function state = ekf7_init(sample, cfg)
%EKF7_INIT Initialize the seven-state attitude EKF from one sensor sample.
%
% Inputs:
%   sample - structure with fields ax, ay, az, mx, my, mz and t.
%   cfg - EKF configuration from ekf7_defaults().
%
% Outputs:
%   state - initialized EKF state structure.
%
% Return:
%   state - structure containing q, bias, P, Q, R and derived Euler angles.

if nargin < 2 || isempty(cfg)
    cfg = ekf7_defaults();
end

roll = atan2(sample.ay, sample.az);
pitch = atan2(-sample.ax, hypot(sample.ay, sample.az));
yaw = yaw_from_mag(sample.mx, sample.my, sample.mz, roll, pitch);

state.q = quat_normalize(euler321_to_quat([roll pitch yaw]));
state.bias = [0 0 0];
state.P = diag([cfg.initial_quaternion_variance * ones(1, 4), ...
                cfg.initial_bias_variance * ones(1, 3)]);
state.Q = diag([cfg.gyro_variance * ones(1, 3), ...
                cfg.gyro_bias_variance * ones(1, 3)]);
state.R = diag([cfg.accel_angle_variance, ...
                cfg.accel_angle_variance, ...
                cfg.mag_angle_variance, ...
                cfg.quaternion_norm_variance]);
state.t = sample.t;
state.euler = quat_to_euler321(state.q);
state.cfg = cfg;
end

function q = euler321_to_quat(eul)
roll = eul(1); pitch = eul(2); yaw = eul(3);
cr = cos(roll/2); sr = sin(roll/2);
cp = cos(pitch/2); sp = sin(pitch/2);
cy = cos(yaw/2); sy = sin(yaw/2);
q = [cr*cp*cy + sr*sp*sy, ...
     sr*cp*cy - cr*sp*sy, ...
     cr*sp*cy + sr*cp*sy, ...
     cr*cp*sy - sr*sp*cy];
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

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end
