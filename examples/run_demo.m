%RUN_DEMO End-to-end attitude-estimation demo and filter comparison.
%
%   Simulates a 60 s IMU dataset, estimates roll/pitch three ways -
%   raw gyro integration, complementary filter, Kalman filter - and
%   compares them against ground truth (plots + RMSE table). Also shows
%   the Kalman filter converging onto the true gyro bias.
%
%   Run from the repository root:
%       >> addpath('src'); run('examples/run_demo.m')
%
%   Author: Mariusz Swistak | License: MIT

clear; close all; clc;
if exist('simulate_imu', 'file') ~= 2
    addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'src'));
end

%% 1. Simulate the sensor
[imu, truth] = simulate_imu(60, 100, 42);
dt = 1 / imu.fs;

%% 2. Three estimators
% (a) naive gyro integration - drifts because of the bias
roll_gyro  = cumsum(imu.gyro(:, 1)) * dt;
pitch_gyro = cumsum(imu.gyro(:, 2)) * dt;

% (b) complementary filter
[roll_cf, pitch_cf] = complementary_filter(imu, 0.5);

% (c) Kalman filter with bias estimation
[roll_kf, pitch_kf, bias_kf] = kalman_attitude(imu);

%% 3. Accuracy (skip the first 5 s of convergence)
idx  = imu.t > 5;
rmse = @(est, ref) sqrt(mean((est(idx) - ref(idx)).^2));

r = rad2deg([rmse(roll_gyro,  truth.roll), rmse(pitch_gyro,  truth.pitch);
             rmse(roll_cf,    truth.roll), rmse(pitch_cf,    truth.pitch);
             rmse(roll_kf,    truth.roll), rmse(pitch_kf,    truth.pitch)]);

fprintf('\nRMSE vs ground truth (deg), t > 5 s\n');
fprintf('%-22s %8s %8s\n', 'method', 'roll', 'pitch');
fprintf('%-22s %8.3f %8.3f\n', 'gyro integration',     r(1,1), r(1,2));
fprintf('%-22s %8.3f %8.3f\n', 'complementary filter', r(2,1), r(2,2));
fprintf('%-22s %8.3f %8.3f\n', 'Kalman filter',        r(3,1), r(3,2));

%% 4. Plots
figure('Name', 'Attitude estimation', 'Position', [80 80 900 600]);

subplot(2, 1, 1); hold on; grid on;
plot(imu.t, rad2deg(truth.roll), 'k',  'LineWidth', 1.5);
plot(imu.t, rad2deg(roll_gyro),  'r:');
plot(imu.t, rad2deg(roll_cf),    'b');
plot(imu.t, rad2deg(roll_kf),    'g');
ylabel('roll (deg)');
legend('truth', 'gyro only', 'complementary', 'Kalman', 'Location', 'best');
title('Roll and pitch estimation');

subplot(2, 1, 2); hold on; grid on;
plot(imu.t, rad2deg(truth.pitch), 'k', 'LineWidth', 1.5);
plot(imu.t, rad2deg(pitch_gyro),  'r:');
plot(imu.t, rad2deg(pitch_cf),    'b');
plot(imu.t, rad2deg(pitch_kf),    'g');
ylabel('pitch (deg)'); xlabel('time (s)');

figure('Name', 'Gyro bias estimation', 'Position', [120 120 900 350]);
hold on; grid on;
plot(imu.t, rad2deg(bias_kf(:, 1)), 'b');
plot(imu.t, rad2deg(bias_kf(:, 2)), 'g');
plot(imu.t([1 end]), rad2deg(truth.gyro_bias(1)) * [1 1], 'b--');
plot(imu.t([1 end]), rad2deg(truth.gyro_bias(2)) * [1 1], 'g--');
xlabel('time (s)'); ylabel('bias (deg/s)');
legend('KF bias x', 'KF bias y', 'true bias x', 'true bias y', ...
       'Location', 'best');
title('Kalman filter converging on the true gyro bias');

%% 5. Bonus: run the same pipeline on a log in the STM32 driver's format
logfile = fullfile(fileparts(mfilename('fullpath')), 'sample_log.txt');
if exist(logfile, 'file') == 2
    real = parse_mpu6050_log(logfile);
    [r_cf, p_cf] = complementary_filter(real, 0.5);
    fprintf('\nsample_log.txt: %d samples at %.0f Hz, ', ...
            numel(real.t), real.fs);
    fprintf('final roll=%.1f deg pitch=%.1f deg\n', ...
            rad2deg(r_cf(end)), rad2deg(p_cf(end)));
end
