# Lab 9 – Gyroscope parameters

Diyorbek Shokirov, 240046

TRIK gyroscope (yaw): offset, drift, range, resolution, noise and scale factor, and a simulated gyro `gyro_sim`
built from them. Rotation run: **Option A** (open loop, rotation on the spot).

| File | Content |
|---|---|
| `lab9_gyro.qrs` | TRIK Studio block program: warm-up 2 min → static 3 min → sin 36 s → rect 36 s → rest 3 s, logging only. Writes `lab9_gyro_240046.csv` on the robot (own name, the robot is shared). |
| `lab9_gyro.csv` | that raw log, all phases, copied from the robot unchanged |
| `robotics_lab9_240046.ipynb` | analysis, `calibrate_gyro`, `gyro_sim`, parameter table, short analysis |

One loop per sample: turn command → motors (`M3 = u`, `M4 = −u`) → **System block**
`self.gr = brick.gyroscope().readRawData()` (raw gyro; blocks have no raw-gyro variable) → one CSV line
`phase, t_us, raw_x, raw_y, raw_z, gx, gy, gz, encL, encR` added to a string, written every 200 lines
(`g` = `read()` in mdeg/s, `t_us` = `read()[3]`, encoders E4 = left, E3 = right, in degrees). Single thread, no Fork.
Rotation: `u = sat±100(A·f(t))`, T = 4 s, A = 30 → 60 → 150 %. Reference: `θ_enc = r/L·(φR − φL)`,
r = 3.75 cm, L = 19.4 cm (Lab 5).

## Results

| Parameter | Value |
|---|---|
| Offset b0 (calibrate_gyro, 10 s) | 0.474 deg/s |
| Bias drift d | −0.036 deg/s per min |
| Heading drift, uncorrected | 26.4 deg/min |
| Range ±ω_max | ±286.5 deg/s (raw at its 16-bit limit) |
| Resolution Δ = raw → deg/s factor | 0.0087 deg/s |
| Noise σ | 0.079 deg/s |
| Scale-factor error CCW / CW | +7.1 / +7.6 % (vs encoder heading) |
| Positive rotation | CCW |

On the robot one loop took ~136 ms (TRIK Studio runs the blocks as Python), not ~10 ms, and `read()[3]` counts
~256-µs ticks, so time is scaled from the 180-s static phase. The slip-check angle was not measured.
