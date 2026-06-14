% Generate synthetic IMU, magnetometer and GPS-like velocity data for EKF tests.
% Outputs:
%   data/synthetic_sensors.csv
%   data/synthetic_truth.csv

clear; clc;

rng(7);

outDir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

dt = 0.02;
t = (0:dt:120).';
n = numel(t);
g = 9.80665;

roll = deg2rad(8)  * sin(2*pi*0.06*t);
pitch = deg2rad(5) * sin(2*pi*0.04*t + 0.7);
yaw = deg2rad(20) * sin(2*pi*0.025*t) + deg2rad(0.25)*t;

euler = [roll pitch yaw];
q = zeros(n, 4);
for k = 1:n
    q(k, :) = eul321_to_quat(euler(k, :));
end

rates = gradient(euler, dt);
gyroBias = [0.012 -0.018 0.008];
gyroNoiseStd = deg2rad(0.08);
accelBias = [0.05 -0.03 0.08];
accelNoiseStd = 0.07;
magBias = [0.03 -0.02 0.01];
magNoiseStd = 0.01;

magNed = [0.23 0.0 0.43];
accel = zeros(n, 3);
mag = zeros(n, 3);
gyro = zeros(n, 3);
gpsVel = zeros(n, 3);

speed = 18 + 3*sin(2*pi*0.02*t);
gpsVel(:, 1) = speed .* cos(yaw);
gpsVel(:, 2) = speed .* sin(yaw);
gpsVel(:, 3) = 0.4*sin(2*pi*0.03*t);

for k = 1:n
    Rbn = body_to_nav(euler(k, :)).';
    accel(k, :) = (Rbn * [0; 0; g]).' + accelBias + accelNoiseStd * randn(1, 3);
    mag(k, :) = (Rbn * magNed.').' + magBias + magNoiseStd * randn(1, 3);
    gyro(k, :) = rates(k, :) + gyroBias + gyroNoiseStd * randn(1, 3);
end

gpsNoiseStd = [0.25 0.25 0.12];
gpsVelMeas = gpsVel + randn(n, 3) .* gpsNoiseStd;

sensors = table(t, accel(:,1), accel(:,2), accel(:,3), ...
    gyro(:,1), gyro(:,2), gyro(:,3), ...
    mag(:,1), mag(:,2), mag(:,3), ...
    gpsVelMeas(:,1), gpsVelMeas(:,2), gpsVelMeas(:,3), ...
    'VariableNames', {'t','ax','ay','az','gx','gy','gz','mx','my','mz','gps_vn','gps_ve','gps_vd'});

truth = table(t, q(:,1), q(:,2), q(:,3), q(:,4), roll, pitch, yaw, ...
    gyroBias(1)*ones(n,1), gyroBias(2)*ones(n,1), gyroBias(3)*ones(n,1), ...
    gpsVel(:,1), gpsVel(:,2), gpsVel(:,3), ...
    'VariableNames', {'t','q0','q1','q2','q3','roll','pitch','yaw','bgx','bgy','bgz','vn','ve','vd'});

writetable(sensors, fullfile(outDir, 'synthetic_sensors.csv'));
writetable(truth, fullfile(outDir, 'synthetic_truth.csv'));

fprintf('Wrote synthetic data to %s\n', outDir);

function q = eul321_to_quat(eul)
roll = eul(1); pitch = eul(2); yaw = eul(3);
cr = cos(roll/2); sr = sin(roll/2);
cp = cos(pitch/2); sp = sin(pitch/2);
cy = cos(yaw/2); sy = sin(yaw/2);
q = [cr*cp*cy + sr*sp*sy, ...
     sr*cp*cy - cr*sp*sy, ...
     cr*sp*cy + sr*cp*sy, ...
     cr*cp*sy - sr*sp*cy];
q = q ./ norm(q);
end

function R = body_to_nav(eul)
roll = eul(1); pitch = eul(2); yaw = eul(3);
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
cy = cos(yaw); sy = sin(yaw);
R = [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr; ...
     sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr; ...
     -sp,   cp*sr,                cp*cr];
end
