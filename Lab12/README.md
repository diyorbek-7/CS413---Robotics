# Lab 12 – Kalman filter (encoders + gyro)

Diyorbek Shokirov, 240046

The robot drives my digits **"46"** on the 12-marker field and estimates its pose `[x, y, θ]` with an EKF:
the encoders predict, the gyro heading corrects. Baseline: 2 runs on the robot. Interventions **T1** (wrong initial
guess) and **T3** (biased gyro) are done by replay of the baseline log (allowed in the task: "robot or replay").

| File | Content |
|---|---|
| `kalman_filter.qrs` | TRIK Studio program (simple version). All filter settings are in the first block (`k2`, `q`, `R_mode`, `N2`, `sb2`, `R_const`, `P22_0`, `theta0`, `bias_on`, `extra_bias`, `pause_node`). |
| `kalman_filter_old.qrs` | my first, longer program. **The two logs were recorded with this one.** |
| `kf_base1.txt`, `kf_base2.txt` | logs of the two baseline runs (old program), unchanged from the robot |
| `robotics_lab12_240046.ipynb` | EKF replay (checked against the robot), route / innovation / P22 / K plots, T1 and T3, summary |

## Program

`kalman_filter.qrs` (simple version), one block per job:

1. Settings block: filter settings, robot (r, B), route, start values.
2. Clear the encoders, **2 s at rest**: gyro bias `b0` = mean rate.
3. For each waypoint, every 10 ms:
   - **encoders:** `d_l, d_r` → `Δs = (d_r + d_l)/2`, `Δθ = (d_r − d_l)/B`
   - **gyro:** `z += (ω − b0)·dt` (dt from `time()`)
   - **EKF** (README §2, only the 3rd column of P because `H = [0 0 1]`):
     - predict: `x += Δs·cos θ`, `y += Δs·sin θ`, `θ += Δθ`, `P02, P12, P22` with
       `Q: σθ² = k2·(|dr|+|dl|)/B² (+ q)`, `σsθ = k2·(|dr|−|dl|)/(2B)`
     - update: `ν = wrap(z − θ)`, `S = P22 + R`, `R = N²·t + σb²·t²`, `K = P22/S`, `θ += K·ν`
   - **steering:** distance and heading error to the waypoint; forward power `(40·d + 10)·cos⁴`, turn power
     `20·atan(2·error)`; next waypoint within **5 cm**. `pause_node` = stop 5 s there.
   - **log**, one line per step: `enc_l, enc_r, gyro, t, x, y, course, P22, innov, S, K, i` (i = 0: calibration).

Tested in the TRIK simulator: all 14 waypoints, clean "46".

**Note:** the two baseline logs were recorded with my first program, `kalman_filter_old.qrs`. It has the same EKF,
the same Q, R, P0 and the same route; it differed in the steering (turn on the spot, then drive, 0.4 s stop at each
waypoint) and in the gyro time (gyro timestamp, 256 µs per tick), and its log has an extra column `ts`.
The notebook replays those logs.

Baseline: `k2 = 5e-5 m`, `N² = 3e-8`, `σb² = 7.6e-7`, `P22_0 = 3e-4`. r = 4.2 cm, B = 19.4 cm (Lab 10).

Route, start A (0, 0) facing +x, cells 0.5 × 1.0 m, cell 2 at +0.7 m. The diagonal moves only bring the robot to a
digit, so the driven path shows exactly "46":
A → C (diagonal), digit 4: C → B → C → F → C → D → E; E → D' (diagonal), digit 6: D' → C' → B' → A' → D' → E' → F'.
End: F' (1.2, 1.0) facing +x.

## Results

Both runs reached all 14 waypoints in ~70 s (one step every ~124 ms). My replay gives the robot's own course within 0.02°.

| Run | inside ±2√S | EKF end estimate to F' | encoder-only end to F' | result |
|---|---|---|---|---|
| baseline 1 | 97 % | 4.3 cm | 6.5 cm | clean "46"; EKF and gyro agree |
| baseline 2 | 95 % | 3.2 cm | 11.5 cm | clean "46"; encoder heading up to 10° off, the EKF did not follow it |
| T1, P22_0 = 1e-6 | 97 % | +1.3 cm vs baseline | – | K = 0.001 at first, 10° error gone after 2.1 s (the 45° turn at the start grows P22) |
| T1, P22_0 = 3e-2 | 99.5 % | +0.7 cm | – | K = 0.98, error gone at the first step |
| T3, R = 2.5e-5 / 7e-4 / growing | 87 / 99 / 96 % | ~1 m off | – | drift 63–64 °/min with every R (bias 0.56 + 0.5 = 1.06 °/s); R can't fix a bias |

- Final pose: not measured with a ruler; by eye the robot stopped almost on F' in both runs.
- Q and R are consistent (95–97 % inside the bound). K falls from ~1 to 0.12 because R grows with t².
- First test runs (not used): the tick measured in 2 s was 4.3 % wrong in one run, and the 0.2-s stop outside the loop
  missed 1–8° of turning per waypoint. Fixed tick and a stop with the EKF running solved both.
- T1 and T3 are replays of run 1 (allowed by the task).

## Questions

1. **T2/T2b – why fix the wheel radius instead of a larger q?** A larger q only makes the filter believe the gyro more.
   The encoders are still wrong every step (the distance too) and the heading gets noisier. As kalmanfilter.net says,
   raising q hides a bad model; the real fix is a correct model.
2. **T3 – why can't R fix a biased gyro?** R is for random noise around the truth. A bias pushes the same way every step,
   so the filter follows it, only faster or slower. Fix: add the bias to the state, `x = [x, y, θ, b]`.
3. **T4 – Q for slip and a turn by hand?** Two parts: the travel part (slip) plus a small time part `q_t·Δt`, so P22 also
   grows at rest. Or make Q bigger when the innovation jumps outside ±2√S.
4. **T1 – what is P0?** How unsure I am about the start. Too small → K ≈ 0, the filter ignores the gyro and keeps the
   wrong start heading for a long time.
5. **Which digits are hard?** Encoders: digits with many turns and U-turns (my 4 has two 180° turns), because every turn
   adds slip. Gyro: long digits / long run time (8, 0, 6), because the bias error grows with time.
