# IMU attitude estimation: sensor fusion in MATLAB

Roll/pitch estimation from a 6-axis IMU (gyroscope + accelerometer),
implemented and compared three ways in **pure base MATLAB** (no
toolboxes): naive gyro integration, a **complementary filter**, and a
**Kalman filter** that also estimates the gyro bias online.

The project includes a physics-based IMU simulator with ground truth,
a regression test suite, and a parser for the log format of my
bare-metal STM32 + MPU-6050 driver
([github.com/Maniek19-ENG/stm32-driver](https://github.com/Maniek19-ENG/stm32-driver)).

Status, December 2026: every result below comes from simulated data.
`examples/sample_log.txt` is a short example in the driver's output format, not a
recording from a sensor. The filters have not been run on data from a real board.

```
                 gyro (fast, drifts)   accel (slow, noisy, unbiased)
                        │                     │
                        ▼                     ▼
        ┌──────────────────────────────────────────────┐
        │  complementary filter   /   Kalman filter     │
        └──────────────────────────────────────────────┘
                        │
                        ▼
              roll & pitch  (+ gyro bias estimate)
```

## Results

RMSE against ground truth on the default 60 s simulation (t > 5 s):

| Method                | Roll RMSE | Pitch RMSE | Notes                     |
|-----------------------|-----------|------------|---------------------------|
| Gyro integration      | ~55°†     | ~80°†      | unbounded drift from bias |
| Complementary filter  | ~1.6°     | ~1.4°      | 3 lines of math, no model |
| Kalman filter         | ~1.6°     | ~1.1°      | + gyro bias to ±0.3 °/s   |

† grows with time, which is the point of the comparison.
Exact numbers are printed by `examples/run_demo.m` and enforced as
regression bounds in `tests/run_tests.m`.

## Quick start

```matlab
>> addpath('src')
>> run('examples/run_demo.m')   % plots + RMSE table
>> run('tests/run_tests.m')     % regression tests (plain assert, no toolbox)
```

Works on MATLAB R2016b+ and GNU Octave 7+.

## Project layout

```
├── src/
│   ├── simulate_imu.m          synthetic IMU with datasheet-level errors
│   ├── accel_to_angles.m       roll/pitch from the gravity vector
│   ├── complementary_filter.m  single-pole gyro/accel blend
│   ├── kalman_attitude.m       2-state KF per axis (angle + gyro bias)
│   └── parse_mpu6050_log.m     imports stm32-driver UART logs
├── examples/
│   ├── run_demo.m              full comparison with plots
│   └── sample_log.txt          example in the driver's log format
├── tests/run_tests.m           assert-based regression suite
└── docs/THEORY.md              derivations and tuning guide
```

## Design notes

- **Why two 2-state filters instead of one 4-state?** Roll and pitch
  dynamics are decoupled in the small-angle measurement model, and two
  identical 2×2 filters are easier to reason about, tune and port to a
  microcontroller (fixed-size matrices, no dynamic allocation).
- **Why estimate the bias?** MEMS gyro bias (≈1–3 °/s for the MPU-6050,
  temperature-dependent) is the dominant error source. The demo plots
  the KF bias states converging onto the true simulated bias within
  seconds, and that is also a regression test.
- **Honest accelerometer model:** the simulator injects linear-
  acceleration bursts that corrupt the accelerometer but not the gyro,
  which is exactly the disturbance sensor fusion exists to reject.

See [docs/THEORY.md](docs/THEORY.md) for the full derivation.

## License

MIT, see [LICENSE](LICENSE).
