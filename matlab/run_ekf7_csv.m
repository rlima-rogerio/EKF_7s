function estimate = run_ekf7_csv(sensor_csv, output_csv)
%RUN_EKF7_CSV Run the corrected seven-state EKF on a sensor CSV file.
%
% Inputs:
%   sensor_csv - path to a CSV with t, accel, gyro, mag and GPS velocity fields.
%   output_csv - optional path for the estimate CSV output.
%
% Outputs:
%   estimate - table with quaternion, Euler angles and gyro bias estimates.
%
% Return:
%   estimate - table written to output_csv when provided.

data = readtable(sensor_csv);
cfg = ekf7_defaults();

first = table_row_to_sample(data, 1);
state = ekf7_init(first, cfg);

n = height(data);
q = zeros(n, 4);
euler = zeros(n, 3);
bias = zeros(n, 3);

for k = 1:n
    sample = table_row_to_sample(data, k);
    if k > 1
        state = ekf7_step(state, sample);
    end
    q(k, :) = state.q;
    euler(k, :) = state.euler;
    bias(k, :) = state.bias;
end

estimate = table(data.t, q(:,1), q(:,2), q(:,3), q(:,4), ...
    euler(:,1), euler(:,2), euler(:,3), ...
    bias(:,1), bias(:,2), bias(:,3), ...
    'VariableNames', {'t','q0','q1','q2','q3','roll','pitch','yaw','bgx','bgy','bgz'});

if nargin >= 2 && ~isempty(output_csv)
    writetable(estimate, output_csv);
end
end

function sample = table_row_to_sample(data, k)
sample.t = data.t(k);
sample.ax = data.ax(k);
sample.ay = data.ay(k);
sample.az = data.az(k);
sample.gx = data.gx(k);
sample.gy = data.gy(k);
sample.gz = data.gz(k);
sample.mx = data.mx(k);
sample.my = data.my(k);
sample.mz = data.mz(k);
if any(strcmp(data.Properties.VariableNames, 'gps_vn'))
    sample.gps_vn = data.gps_vn(k);
    sample.gps_ve = data.gps_ve(k);
    sample.gps_vd = data.gps_vd(k);
else
    sample.gps_vn = 0;
    sample.gps_ve = 0;
    sample.gps_vd = 0;
end
end
