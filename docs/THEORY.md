# Theory and tuning notes

## 1. The problem

A MEMS IMU gives two imperfect attitude sources:

- **Gyroscope** — integrating angular rate gives smooth, low-latency
  angles, but any bias `b` integrates into drift: `err(t) ≈ b·t`.
  At the MPU-6050's typical 1–3 °/s bias that is ruinous within seconds.
- **Accelerometer** — the gravity direction gives absolute (drift-free)
  roll/pitch, but every linear acceleration and vibration appears as
  spurious tilt, and per-sample noise is high.

The two error spectra are complementary: gyro errors live at low
frequency, accelerometer errors at high frequency. Fusion exploits this.

Angle conventions: ZYX Euler, no yaw observability without a
magnetometer, so only roll `φ` and pitch `θ` are estimated:

    roll  = atan2(ay, az)
    pitch = atan2(-ax, sqrt(ay² + az²))

## 2. Complementary filter

    angle[k] = α·(angle[k-1] + ω·dt) + (1-α)·angle_accel[k]
    α = τ / (τ + dt)

This is a single-pole high-pass on the integrated gyro plus the matching
low-pass on the accelerometer, crossing over at `f_c = 1/(2πτ)`.
With `τ = 0.5 s` and `fs = 100 Hz`, `α ≈ 0.995`.

Choosing τ: larger τ trusts the gyro longer (better vibration rejection,
slower bias recovery); smaller τ tracks the accelerometer (faster
recovery, more noise). It does **not** estimate the bias — the residual
steady-state error is roughly `b·τ` (≈0.3° here), which is why the
Kalman filter wins.

## 3. Kalman filter with bias state

Per axis, state `x = [angle; bias]`, gyro rate `ω` as control input:

    x[k|k-1] = A·x[k-1] + B·ω ,   A = [1 -dt; 0 1] ,  B = [dt; 0]
    P[k|k-1] = A·P·Aᵀ + Q      ,   Q = diag(q_angle, q_bias)·dt

Measurement is the accelerometer angle, `H = [1 0]`, variance `R`:

    K = P·Hᵀ / (H·P·Hᵀ + R)
    x = x + K·(z − H·x)
    P = (I − K·H)·P

Because the bias state is driven only through the Kalman gain, the
filter automatically learns whatever constant offset makes the
integrated gyro agree with the long-term accelerometer mean — the demo
shows both bias states converging to the true simulated values.

### Tuning

| Knob      | Meaning                          | Raise it when...                  |
|-----------|----------------------------------|-----------------------------------|
| `q_angle` | trust in the rate model          | dynamics are faster than modelled |
| `q_bias`  | how fast the bias may wander     | bias drifts with temperature      |
| `r_angle` | accel angle variance             | environment is vibration-heavy    |

Defaults (0.001 / 0.003 / 0.03) are the values widely used with the
MPU-6050 and validated by the regression tests in `tests/run_tests.m`.

## 4. Limitations / possible extensions

- No yaw: needs a magnetometer (or vision/GPS) — the natural next step
  is a quaternion EKF or a Madgwick/Mahony filter.
- The linear measurement model assumes accel angles are valid at every
  step; a production filter would gate updates when |‖f‖ − g| is large
  (easy to add: skip the update step for those samples).
- Euler angles gimbal-lock at pitch = ±90°; fine for the ±25° regime
  simulated here, quaternions otherwise.
