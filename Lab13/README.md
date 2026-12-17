# Lab 13 – Move to pose, stability analysis

Diyorbek Shokirov, 240046 — CSC 413 Robotics, Week 13

| File | Content |
|---|---|
| `move_to_pose_sim.qrs` | program for the 2D model, digits "46" |
| `move_to_pose_real.qrs` | program for the real robot (same blocks, only r, B, gyro sign, motor gain, dead zone and power limit differ) |
| `move_to_pose_sim_old.qrs`, `move_to_pose_real_old.qrs` | my first, longer version with the same math. **All logs here were recorded with it.** |
| `robotics_lab13_240046.ipynb` | notebook: eigenvalues and conditions, the four gain sets, time constants, waypoints, real run; runs top to bottom on the logs |
| `sim_logs/` | 2D-model logs: `pose_A..D_*.txt` (one pose step, four gain sets), `digits_turn.txt`, `digits_bisector.txt` |
| `lab13_run1.txt`, `lab13_run2.txt` | real robot, final gains: digits "46" and the pose step |
| video | real run 1 (digits) with the final gains: link in the submission |

## 1. Program

The pose comes from my Lab 12 EKF (encoders predict, gyro heading updates). Each loop step computes

```
rho   = sqrt(dx^2 + dy^2)
alpha = wrap(atan2(dy, dx) - theta)
beta  = wrap(theta_goal - theta - alpha)
steer = (k_alpha * alpha + k_beta * beta) / cw      -- [%]
uL = k_rho * rho / cv - steer,   uR = k_rho * rho / cv + steer
s  = max(|uL|, |uR|) / U_max;  if s > 1: uL, uR divided by s   -- both wheels, keeps the curvature
uL, uR += DZ * sgn(u)                                           -- floor friction (real robot only)
```

The gains are written in **robot units** in the first block; `cv = r*Km` and `cw = 2*r*Km/B` turn them into motor power.
Two waypoints at the same place mean *turn on the spot* (P controller on the heading error, 18–30 %, done below 0.1 rad).
A drive waypoint is reached when `rho < 3 cm` (timeout 20 s).

**Blocks:** Settings → Route 46 → Calibration (2 s at rest) → Gyro bias → for each pose: Odometry → Gyro angle →
Kalman filter → rho, alpha, beta → *Move to pose* or *Turn on the spot* → motors → log.

**Old and new program:** the `_old` files choose the experiment with `RUN`: `RUN = 1` digits "46", `RUN = 2` pose step
A (0, 0, 0°) → B′ (1.2, 0, −90°), `RUN = 3` digits with bisector corners. The new files are a simpler layout of the same
controller, EKF, gains, route and log columns, for the digits (the pose-step route is in a comment in the route block).
In the 2D model both drive the same path (difference below 1 mm). The new real-robot file was not run on the robot yet.

## 2. Stability analysis

**Polar kinematics.** From $\dot x = v\cos\theta$, $\dot y = v\sin\theta$, $\dot\theta = \omega$ with $\Delta x = \rho\cos(\alpha + \theta)$, $\Delta y = \rho\sin(\alpha + \theta)$:
$\dot\rho = (\Delta x\,\dot{\Delta x} + \Delta y\,\dot{\Delta y})/\rho = -v\cos\alpha$; the bearing $\alpha + \theta$ turns at $v\sin\alpha/\rho$, so
$\dot\alpha = v\sin\alpha/\rho - \omega$; and $\beta = \theta_g - (\alpha + \theta)$ gives $\dot\beta = -v\sin\alpha/\rho$.

**Closed loop.** With $v = k_\rho\rho$, $\omega = k_\alpha\alpha + k_\beta\beta$ the $1/\rho$ cancels ($v/\rho = k_\rho$):
$\dot\rho = -k_\rho\rho\cos\alpha$, $\dot\alpha = k_\rho\sin\alpha - k_\alpha\alpha - k_\beta\beta$, $\dot\beta = -k_\rho\sin\alpha$.

**Linearized at the goal** ($\sin\alpha \approx \alpha$, $\cos\alpha \approx 1$), $\det(\lambda I - A) = (\lambda + k_\rho)(\lambda^2 + (k_\alpha - k_\rho)\lambda - k_\rho k_\beta)$:

$$A = \begin{bmatrix}-k_\rho & 0 & 0\\ 0 & -(k_\alpha - k_\rho) & -k_\beta\\ 0 & -k_\rho & 0\end{bmatrix},\qquad
\lambda_1 = -k_\rho,\quad \lambda_{2,3} = \frac{-(k_\alpha - k_\rho) \pm \sqrt{(k_\alpha - k_\rho)^2 + 4k_\rho k_\beta}}{2}$$

**Conversion to TRIK power.** A wheel turns at $K_m u$ rad/s for $u$ %, so $v = rK_m u_v$, $\omega = \frac{2rK_m}{B}u_\omega$. TRIK gain = robot gain / $c$:

| | r [m] | B [m] | $K_m$ [rad/s per %] | $c_v = rK_m$ [m/s per %] | $c_\omega = 2rK_m/B$ [rad/s per %] |
|---|---|---|---|---|---|
| 2D model | 0.028 | 0.154 | 0.098 (measured in the model with a first run) | 0.00274 | 0.0356 |
| real robot | 0.042 | 0.194 | 0.109 (Lab 5: 12.1 V / (100 $k_e$), lifted wheels) | 0.00458 | 0.0472 |

**My gain sets** (robot units [1/s]; TRIK = $k_\rho$ [%/m], $k_\alpha$, $k_\beta$ [%/rad]):

| Set | $k_\rho, k_\alpha, k_\beta$ | TRIK sim | TRIK real | Eigenvalues | Stable | Real roots | Strong margin | τ [s] |
|---|---|---|---|---|---|---|---|---|
| **A final** | 0.6, 2.0, −0.8 | 219, 56, −22 | 131, 42, −17 | −0.60, −0.60, −0.80 | yes | yes | **+0.28** | 1.67, 1.67, 1.25 |
| B | 0.6, 2.0, 0 | 219, 56, 0 | 131, 42, 0 | −0.60, −1.40, **0** | no (marginal) | yes | +1.62 | 1.67, 0.71, ∞ |
| C | 0.6, 0.3, −0.8 | 219, 8.4, −22 | 131, 6.4, −17 | −0.60, **+0.15 ± 0.68j** | no | no | −1.42 | — |
| D | 0.6, 2.0, −2.5 | 219, 56, −70 | 131, 42, −53 | −0.60, −0.70 ± 1.00j | yes | no | **−2.55** | 1.67, 1.43 |

Set A is chosen near critical damping: the slow heading mode is as fast as the $\rho$ mode, the roots are still real and the
strong-stability margin is positive. A more negative $k_\beta$ would speed the heading up but makes the roots complex and kills strong
stability (set D). $K_m$ multiplies every gain, so it cancels out of all three conditions: an error in $K_m$ only changes the time constants.

## 3. Predicted vs simulated (pose step A (0, 0, 0°) → B′ (1.2, 0, −90°), 2D model)

| Set | Predicted | Simulated |
|---|---|---|
| A | smooth approach, $\alpha$ stays in ±90° | smooth S-curve, max $\lvert\alpha\rvert$ 38°, $\rho$ falls all the time, 3 cm reached in 12.7 s, heading still 11° off (fixed by the last turn on the spot) |
| B | $\lambda = 0$: reaches the point, heading not controlled | drives straight, arrives exactly **90° off** |
| C | unstable oscillation | turns away, $\lvert\alpha\rvert$ up to 129°, $\rho$ grows to 1.8 m, stopped by the timeout |
| D | locally stable but not strongly stable: $\alpha$ may leave ±90° | $\alpha$ reaches −94°, $\rho$ stops falling for 5 s and grows 1.4 cm (the goal is behind; the robot would need to reverse), loop up to y = 0.82 m; only 1.4° heading error, but still 3.7 cm away after 20 s |

## 4. Time constants from the logs

Fit of $\ln\rho$ and $\ln\lvert\beta\rvert$ against $t$ on the last 25 cm of each drive segment (notebook section 3). The prediction uses
$K_m$ measured in the same log (wheel angle / (power × time) while driving), because the gains really acting are the designed ones × $K_{m,meas}/K_{m,prog}$.

| | loop | $K_m$ program / measured | $1/\lvert\lambda_1\rvert$ | τ_ρ measured (median, 14 segments) | $1/\lvert\lambda_{2,3}\rvert$ | τ_β measured (pose step) | β overshoot past 0 |
|---|---|---|---|---|---|---|---|
| 2D model | 10 ms | 0.098 / 0.096 | 1.70 s | 1.68 s | 1.70, 1.28 s | 2.03 s | 0° |
| real robot | 152 ms | 0.109 / 0.146 | 1.25 s | 0.57 s | 1.25, 0.94 s | — (β grows past 0) | 25° |

- **2D model:** ρ matches $1/\lvert\lambda_1\rvert$ within 1 %. β decays ~19 % slower than the slow eigenvalue, because two modes (−0.6, −0.8) add up and the fit starts before the fast one has died out.
- **Real robot:** ρ falls about twice as fast as predicted near the goal. The dead-zone push (+10 % on each wheel) works like an extra constant speed ≈ $rK_m\cdot 10$ ≈ 6 cm/s, which is as big as $k_\rho\rho$ when ρ ≈ 8 cm, so the approach is no longer exponential. β is not a decaying exponential at all: it overshoots zero by 25° (heading 32° past −90° at 3 cm). The real heading loop is less damped than $A$ predicts.

## 5. Assumptions of §3 on the real robot

| Assumption | Check on the real robot | Holds? |
|---|---|---|
| Motor dynamics neglected | $T_m$ = 0.13 s (Lab 5): motor pole 7.7 1/s vs fastest closed-loop pole 0.8 × 0.146/0.109 = 1.07 1/s (ratio ~7). But the steering loop itself has gain $k_\alpha$ ≈ 2.7 1/s and sees the motor lag plus the held command (~0.2 s in total, $k_\alpha \cdot 0.2$ ≈ 0.5) | **partly**: poles are well separated, but the extra lag removes damping (β overshoot 25°, heading 32° past the goal). A model with $T_m$ and the 152 ms hold gives part of this (−103° instead of −122°) |
| Linearization is local | wheels at the 25 % limit while ρ > ~0.2 m, and in the pose step one wheel stayed at the limit until 2 cm (large α and β ask for a lot of steering). Scaling both wheels keeps the path, only time stretches | **only near the goal**: the eigenvalues only describe the last ~20 cm |
| Continuous time | loop 152 ms (slower than the 10–20 ms of the lecture): $\lvert\lambda\rvert_{max}\,dt$ = 1.07 × 0.152 = 0.16 | **yes for the eigenvalues** (0.16 < 1), but it adds to the lag above |
| Perfect pose | the controller drives the **EKF** pose: it says (1.19, 1.01) at F′ and (1.19, 0.01, −93°) at B′. Wheel slip moves x, y without the encoders seeing it (the gyro only corrects the heading) | **partly**: the robot reaches the *estimated* pose; the true end pose was not measured by hand (see the video) |
| Motor model (not in §3) | $K_m$ on the floor 0.146 vs 0.109 from Lab 5 (lifted): every gain is 34 % larger, time constants 25 % shorter, the three conditions do not change. Floor friction is not in the model; the `DZ = 10 %` push makes the approach faster than exponential | **no**: $K_m$ and friction are different on the floor |

## 6. Waypoints for "46" and the sharp corners

Start A (0, 0) facing +x; cell 0.5 × 1 m, cell 2 starts at x = 0.7 m (same field as Lab 12). θ = direction of the outgoing segment,
last point = incoming direction. The diagonals A→C and E→D′ only bring the robot to a digit.

| # | point | x [m] | y [m] | θ [°] | | # | point | x [m] | y [m] | θ [°] | |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | A | 0 | 0 | 0 | start | 14 | E | 0 | 1 | −35.5 | turn |
| 1 | A | 0 | 0 | 45 | turn | 15 | D′ | 0.7 | 0.5 | −35.5 | drive |
| 2 | C | 0.5 | 0.5 | 45 | drive | 16 | D′ | 0.7 | 0.5 | 0 | turn |
| 3 | C | 0.5 | 0.5 | −90 | turn | 17 | C′ | 1.2 | 0.5 | 0 | drive |
| 4 | B | 0.5 | 0 | −90 | drive | 18 | C′ | 1.2 | 0.5 | −90 | turn |
| 5 | B | 0.5 | 0 | 90 | turn | 19 | B′ | 1.2 | 0 | −90 | drive |
| 6 | C | 0.5 | 0.5 | 90 | drive | 20 | B′ | 1.2 | 0 | 180 | turn |
| 7 | F | 0.5 | 1 | 90 | drive | 21 | A′ | 0.7 | 0 | 180 | drive |
| 8 | F | 0.5 | 1 | −90 | turn | 22 | A′ | 0.7 | 0 | 90 | turn |
| 9 | C | 0.5 | 0.5 | −90 | drive | 23 | D′ | 0.7 | 0.5 | 90 | drive |
| 10 | C | 0.5 | 0.5 | 180 | turn | 24 | E′ | 0.7 | 1 | 90 | drive |
| 11 | D | 0 | 0.5 | 180 | drive | 25 | E′ | 0.7 | 1 | 0 | turn |
| 12 | D | 0 | 0.5 | 90 | turn | 26 | F′ | 1.2 | 1 | 0 | drive (end) |
| 13 | E | 0 | 1 | 90 | drive | | | | | | |

**Sharp corners.** All corners of "46" are 90°, 135° or 180°. I used **option 1**: arrive with θ_in, turn on the spot to θ_out.
In the 2D model this draws a readable "46" in 104 s (corners within 3 cm). **Option 2** (one pose per corner with the bisector
heading, `RUN = 3`) never stops, but rounds every corner into a loop, and at the 180° turns (B, F) the robot arrives sideways with the
next goal behind it ($\lvert\alpha\rvert$ up to 118°, outside the strong-stability region). It takes the same time (102 s), so option 1 is used on the robot.

## 7. Real run (final gains, set A)

| | Digits "46" (`RUN = 1`) | Pose step (`RUN = 2`) |
|---|---|---|
| time | 64 s, all 26 waypoints | 9 s |
| EKF end pose | (1.19, 1.01) m, −21° (goal F′ (1.2, 1.0), 0°) | (1.19, 0.01) m, −93° (goal B′ (1.2, 0), −90°) |
| path | readable "46"; strokes bend, median 3.4 cm and worst 9 cm off the line (2D model: 2.5 / 3 cm) | swing up to y = 0.38 m (2D model 0.24 m); heading 32° past the goal at 3 cm, fixed by the last turn on the spot |

The last point of the digits is a drive point (no turn after it), so the robot stops with the heading it has at 3 cm (−21°).

**Conclusion.** The stability analysis predicts the 2D model almost exactly: time constants within 1–19 %, and all four gain sets
behave as their eigenvalues and margins say. On the real robot the conditions still hold (they don't depend on $K_m$), and the robot is
stable and reaches every pose. But the motion is less damped and faster near the goal than predicted, because of three things the linear
model leaves out: the floor motor gain, the friction push, and the lag of motor + 152 ms loop. Better: a faster loop (log less often)
and a smaller $k_\alpha$, or a dead zone compensated only when the wheel is at rest.
