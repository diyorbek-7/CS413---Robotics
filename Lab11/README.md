# Lab 11 – Complementary filter

Diyorbek Shokirov, 240046

Same program and controller as Lab 10 (digits **"46"**), the course now comes from a complementary filter:
`course = K * (course + gyro_inc) + (1 - K) * course_odom`, runs with K = 0.98, 0.5, 0.02 and a hand disturbance.

| File | Content |
|---|---|
| `complementary_filter.qrs` | TRIK Studio program: own gyro calibration + filter. `K` and `STATIC` are the first two lines of the setup block. |
| `calib_check.txt` | calibration check: `STATIC = 1` (motors off, K = 1), 60 s at rest |
| `cf_098.txt`, `cf_050.txt`, `cf_002.txt` | logs of the three runs, unchanged from the robot |
| `robotics_lab11_240046.ipynb` | calibration check, recomputation, course plots, trajectories (robot estimate and gyro path), comparison table, what-if K, analysis |
| `1.MOV`, `2.MOV`, `3.MOV` | videos of runs 1–3 (K = 0.98, 0.5, 0.02) |

## Program

1. **Calibration** (not the built-in one, my Lab 9 method): 10 s at rest (Lab 9: b0(T) is flat after 10 s). First 3 s →
   mean and std of `gz`; then `b0` = mean of the samples within 3 std of that mean, so a spike or a bump can't move it.
   Also the length of one gyro timestamp tick. CCW is positive for both the gyro and `course_odom`.
   **s = 0:** Lab 9 measured +7 % against the encoder heading with the wrong r = 3.75 cm; Lab 10 with r = 4.2 cm showed the
   raw gyro and the encoders agree within 1 %.
2. Every cycle: `course_odom = (theta_r − theta_l)·r/B`, `gyro_inc = (gz − b0)/(1 + s)·dt` (dt from the gyro timestamps,
   trapezoid), then the filter line, then `x`, `y` and the Lab 10 turn-then-drive controller.
3. The robot beeps (high tone) when segment 4 starts (40-cm line down): the disturbance is done there in every run.
4. Log: `t_ms, ts, encL, encR, gz, bias, course, i` (raw wheels and gyro, so every course can be recomputed offline).

r = 4.2 cm, B = 19.4 cm. Waypoints [cm]: start (0, 0) facing +x, then (0,−20) (20,−20) (20,0) (20,−40) (40,−40)
(40,−20) (60,−20) (60,−40) (40,−40) (40,0) (60,0).

## Results

**Calibration check:** b0 = 0.509 deg/s (my recomputation: the same, 0 spikes), course after 63 s +1.02° →
**1.17 deg/min**, slightly over the 1 deg/min limit. The course was flat for 30 s, then the bias changed by
~0.03 deg/s (robot not warmed up, as in Lab 9). Fix: 2–3 min warm-up before calibrating.

| Run | K | τ (s) | max \|distance\| (cm) | RMS distance (cm) | mean \|courseAngle\| (°) | final error (cm) | behaviour after the disturbance |
|---|---|---|---|---|---|---|---|
| 1 | 0.98 | 8.54 (dt 174 ms) | 10.3 | 4.6 | 27.1 | 5.8 | turned 38° right, both sensors saw it; steered back to the line in ~1.5 s, finished the 46 |
| 2 | 0.5 | 0.12 (dt 115 ms) | 6.9 | 2.7 | 19.8 | 3.1 | turned 50° right at the end of segment 4; went on to waypoint 5, finished the 46 |
| 3 | 0.02 | 0.002 (dt 104 ms) | 12.2 | 3.9 | 20.0 | 4.2 | turned 47° left, both sensors saw it; steered back in ~1.2 s, finished the 46 |

(Distances on the gyro path = encoder path drawn with the gyro course, the best guess of the real motion; the robot's
own estimates end 0.4–1.8 cm from the last waypoint.)

- The wheels rolled while I turned the robot, so the encoders saw the hand turn as well as the gyro
  (gyro / encoders −38/−37°, −53/−49°, +47/+47°). That is why the three K values behave almost the same.
- Runs 2 and 3 are practically odometry only: τ = 0.12 s and 0.002 s is shorter than one loop. Only K = 0.98 mixes in
  the gyro (τ = 8.5 s). τ ≥ 5 s needs K ≥ 0.966 at dt = 174 ms.
- Slip corrupts the path (always from the encoders) and, if the wheels slip while turning, `course_odom`; the filter can
  only fix the course, and only for times shorter than τ.
- Choice: K ≈ 0.98–0.99. A fixed K trusts the encoders the same when they slip; the Kalman filter (Week 12) adapts this.

Videos of the three runs: [1.MOV](1.MOV) (run 1, K = 0.98), [2.MOV](2.MOV) (run 2, K = 0.5),
[3.MOV](3.MOV) (run 3, K = 0.02).
