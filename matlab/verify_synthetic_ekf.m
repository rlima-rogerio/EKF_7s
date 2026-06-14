%VERIFY_SYNTHETIC_EKF Generate synthetic data and run the corrected EKF.

clear; clc;

rootDir = fileparts(fileparts(mfilename('fullpath')));
dataDir = fullfile(rootDir, 'data');
addpath(fullfile(rootDir, 'matlab'));

run(fullfile(rootDir, 'matlab', 'generate_synthetic_sensors.m'));

sensorCsv = fullfile(dataDir, 'synthetic_sensors.csv');
truthCsv = fullfile(dataDir, 'synthetic_truth.csv');
estimateCsv = fullfile(dataDir, 'matlab_ekf7_estimate.csv');

estimate = run_ekf7_csv(sensorCsv, estimateCsv);
truth = readtable(truthCsv);

rollErr = wrap_pi_local(estimate.roll - truth.roll);
pitchErr = wrap_pi_local(estimate.pitch - truth.pitch);
yawErr = wrap_pi_local(estimate.yaw - truth.yaw);

rmseDeg = rad2deg(sqrt(mean([rollErr pitchErr yawErr].^2, 1)));

fprintf('EKF7 synthetic RMSE [deg]: roll=%.3f pitch=%.3f yaw=%.3f\n', ...
    rmseDeg(1), rmseDeg(2), rmseDeg(3));
fprintf('Wrote MATLAB EKF estimate to %s\n', estimateCsv);

function y = wrap_pi_local(x)
y = atan2(sin(x), cos(x));
end
