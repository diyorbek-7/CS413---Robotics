# Lab 10 – Odometry and gyroscope localization

Diyorbek Shokirov, 240046

The robot drives my digits **"46"** twice with the same program and controller. Only the course is different:
run A uses the encoders, run B uses the gyro (b0 and s from Lab 9).

| File | Content |
|---|---|
| `lab10.qrs` | TRIK Studio block program. `MODE = 0` → run A, `MODE = 1` → run B (first line of the setup block). |
| `lab10_runA.txt`, `lab10_runB.txt` | logs from the robot (`lab10_runA/B_240046.txt`), unchanged |
| `robotics_lab10_240046.ipynb` | recomputation of both methods from both logs, comparison table, plots, short analysis |

## Program

1. Clear the encoders, 10 s at rest: gyro bias `b0` = mean of `gz` (not the built-in calibration), and the
   length of one gyro timestamp tick = 10 s / (ticks in the 10 s).
2. For every waypoint: **turn on the spot** (30 % power, down to 18 % near the end) until the heading error is
   below 0.1 rad, then **drive** (25 % power, P-controller on the heading) until the waypoint is passed, stop 0.2 s.
   Fastest turn ≈ 120 °/s, below the gyro limit of 286 °/s (Lab 9). A segment that takes more than 20 s is skipped.
3. Localization every cycle:
   - `path = (theta_r + theta_l) * r / 2`, `course_odom = (theta_r - theta_l) * r / B` (left = E4, right = E3)
   - `gyro_inc = (gz - b0) / (1 + s) * dt`, `dt` from the gyro timestamps, trapezoid rule
   - `course = course_odom` (A) or `course + gyro_inc` (B); `x += Δpath·cos(course)`, `y += Δpath·sin(course)`
4. Log: `t_ms, ts, encL, encR, gz, i, x, y, course, course_odom, course_gyro, PL, PR`, written every 50 lines.

r = 4.2 cm (wheel diameter 8.4 cm), B = 19.4 cm, s = −0.041 (Lab 9 recomputed with r = 4.2 cm:
(1 + 0.074)·3.75/4.2 − 1). Waypoints [cm]: start (0, 0) facing +x, then
(0,−20) (20,−20) (20,0) (20,−40) (40,−40) (40,−20) (60,−20) (60,−40) (40,−40) (40,0) (60,0).

## Results

Both runs reached all 11 waypoints (49 s and 48 s, one line every ~120 ms).

| | Run A (encoders) | Run B (gyro) |
|---|---|---|
| mean \|d_course\| | 6.9° | 5.2° |
| total path (ideal 260 cm) | 326.0 cm (+25.4 %) | 330.3 cm (+27.1 %) |
| final position error, own estimate | 2.4 cm | 1.4 cm |
| final position error, other sensor (offline) | 8.2 cm | 4.2 cm |
| final course error, own estimate | +4.7° | −8.5° |
| gyro − encoder course at the end | −18° | −15° |

- Run B is a bit closer in course; the path errors are the same because the path comes from the encoders in both
  runs. The +25 % comes from my controller: 20–30° overshoot after every turn, then a curved drive back.
- Error source: systematic. The gyro (with s = −0.041) counts ~5 % more turning than the encoders in every turn
  (B_eff = 18.5 ± 0.7 cm vs 19.4 cm), so with r = 4.2 cm the raw gyro and the encoders almost agree. No gyro
  saturation (max 124 of 286 deg/s), bias change ~0.3° per run, about ±5° scatter per turn from slip and the
  120-ms gyro sampling.
- Next (Lab 11): complementary filter, gyro for the turns, encoders against slow drift.
