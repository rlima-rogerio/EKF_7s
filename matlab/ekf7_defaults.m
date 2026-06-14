function cfg = ekf7_defaults()
%EKF7_DEFAULTS Return default parameters for the seven-state attitude EKF.
%
% Inputs:
%   None.
%
% Outputs:
%   cfg - structure with sampling, process noise and measurement noise values.
%
% Return:
%   cfg - EKF configuration structure.

cfg.dt_default = 0.02;
cfg.gravity = 9.80665;

cfg.gyro_variance = 68.81e-5;
cfg.gyro_bias_variance = 201.93e-3;
cfg.accel_angle_variance = 2.5e-3;
cfg.mag_angle_variance = 4.0e-3;
cfg.quaternion_norm_variance = 1.0e-9;

cfg.initial_quaternion_variance = 10.0;
cfg.initial_bias_variance = 0.25;
cfg.min_dt = 1.0e-6;
cfg.max_dt = 1.0;
end
