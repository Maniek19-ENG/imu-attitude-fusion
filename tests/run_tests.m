%RUN_TESTS Regression tests for the attitude-fusion toolbox.
%
%   From the repository root:
%       >> addpath('src'); run('tests/run_tests.m')
%
%   Every check uses plain assert() so the suite runs on base MATLAB
%   (and GNU Octave) without any test framework.
%
%   Author: Mariusz Swistak | License: MIT

clear; clc;
if exist('simulate_imu', 'file') ~= 2
    addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'src'));
end
n_pass = 0;

%% accel_to_angles: exact on noise-free gravity vectors
g = 9.81;
[r, p] = accel_to_angles([0 0 g]);                 % level
assert(abs(r) < 1e-12 && abs(p) < 1e-12);
[r, ~] = accel_to_angles([0 g*sind(30) g*cosd(30)]);   % 30 deg roll
assert(abs(rad2deg(r) - 30) < 1e-9);
[~, p] = accel_to_angles([-g*sind(20) 0 g*cosd(20)]);  % 20 deg pitch
assert(abs(rad2deg(p) - 20) < 1e-9);
n_pass = n_pass + 1; fprintf('PASS accel_to_angles\n');

%% simulate_imu: shapes, determinism, plausible magnitudes
[imu, truth] = simulate_imu(10, 100, 7);
assert(numel(imu.t) == 1000);
assert(isequal(size(imu.gyro), [1000 3]));
assert(isequal(size(imu.accel), [1000 3]));
imu2 = simulate_imu(10, 100, 7);
assert(isequal(imu.gyro, imu2.gyro));              % same seed, same data
assert(max(abs(rad2deg(truth.roll))) < 45);
n_pass = n_pass + 1; fprintf('PASS simulate_imu\n');

%% complementary filter: beats raw gyro integration
[imu, truth] = simulate_imu(60, 100, 42);
dt = 1 / imu.fs;
roll_gyro = cumsum(imu.gyro(:, 1)) * dt;
[roll_cf, ~] = complementary_filter(imu, 0.5);
idx = imu.t > 5;
e_gyro = sqrt(mean((roll_gyro(idx) - truth.roll(idx)).^2));
e_cf   = sqrt(mean((roll_cf(idx)   - truth.roll(idx)).^2));
assert(e_cf < e_gyro / 2, 'complementary should be far better than gyro');
assert(rad2deg(e_cf) < 3, 'complementary RMSE should be < 3 deg');
n_pass = n_pass + 1; fprintf('PASS complementary_filter\n');

%% Kalman filter: accuracy + bias convergence
[roll_kf, pitch_kf, bias_kf] = kalman_attitude(imu);
e_kf = sqrt(mean((roll_kf(idx) - truth.roll(idx)).^2));
assert(rad2deg(e_kf) < 2, 'Kalman roll RMSE should be < 2 deg');
e_kfp = sqrt(mean((pitch_kf(idx) - truth.pitch(idx)).^2));
assert(rad2deg(e_kfp) < 2, 'Kalman pitch RMSE should be < 2 deg');
bias_err = abs(bias_kf(end, :) - truth.gyro_bias(1:2));
assert(all(rad2deg(bias_err) < 0.5), 'bias should converge within 0.5 deg/s');
n_pass = n_pass + 1; fprintf('PASS kalman_attitude\n');

%% log parser: round-trip a generated file
tmp = [tempname '.txt'];
fid = fopen(tmp, 'w');
fprintf(fid, '# comment line\n');
fprintf(fid, 't=%dms ax=%.3fg ay=%.3fg az=%.3fg gx=%ddps gy=%ddps gz=%ddps T=25.000C\n', ...
        [ (0:9)' * 10, zeros(10,1), zeros(10,1), ones(10,1), ...
          ones(10,1), -2*ones(10,1), zeros(10,1) ]');
fclose(fid);
real = parse_mpu6050_log(tmp);
delete(tmp);
assert(numel(real.t) == 10);
assert(abs(real.fs - 100) < 1e-9);
assert(abs(real.accel(1, 3) - 9.81) < 1e-9);
assert(abs(rad2deg(real.gyro(1, 2)) + 2) < 1e-9);
n_pass = n_pass + 1; fprintf('PASS parse_mpu6050_log\n');

fprintf('\nAll %d test groups passed.\n', n_pass);
