# Control design: controller C1

This chapter explains how the robot follows its path and why the controller was designed this way.
It is written for readers who have not seen the code. Controller C1 combines a dynamic
**feed-forward**, a **gain-scheduled discrete linear–quadratic regulator (LQR)** and a **latency
compensator**, and it outputs motor voltages. In simulation it finishes both course tasks in
7.6–7.8 s at up to 1.4 m/s with no tape contact; the largest lateral error is 10.4 mm in Gazebo.
It has not been run on the real robot yet.

## Symbols

| Symbol | Meaning | Value | Unit |
|---|---|---|---|
| $x, y, \psi$ | robot pose in the track frame (axle centre, heading) | | m, m, rad |
| $v, \Omega$ | forward speed and yaw rate | | m/s, rad/s |
| $\omega_R, \omega_L$ | wheel speeds | | rad/s |
| $V_R, V_L$ | motor voltages (controller output) | | V |
| $m$ | robot mass with the 0.4 kg added load | 1.857 | kg |
| $d$ | centre of mass ahead of the axle | 0.0350 | m |
| $m_{eq}$, $J_{eq}$ | equivalent mass and yaw inertia (wheel inertia included) | 1.906, 0.01229 | kg, kg·m² |
| $b$, $r$ | track width, wheel radius | 0.1885, 0.0325 | m |
| $R_a$ | motor winding resistance | 9.23 | Ω |
| $k_t$, $k_e$ | torque and back-EMF constants, at the wheel (gear 1:10.65) | 0.0672, 0.1952 | N·m/A, V·s/rad |
| $I_0$ | motor friction (no-load) current | 0.06 | A |
| $T_{rr}$ | rolling-resistance torque per wheel | 0.0032 | N·m |
| $\omega_s$ | speed scale of the smooth friction model $\tanh(\omega/\omega_s)$ | 0.5 | rad/s |
| $V_{bat}$ | usable battery voltage | 10.6 | V |
| $I_{stall}$ | driver current limit | 1.3 | A |
| $T_s$ | controller sample time | 0.01 | s |
| $T_{act}$ | actuation delay (command to motor) | 0.01 | s |
| $e_y, e_\psi, e_v, e_\Omega$ | lateral, heading, speed and yaw-rate errors | | m, rad, m/s, rad/s |
| $\kappa$ | path curvature | | 1/m |
| $v_r, a_r, \Omega_r, \alpha_r$ | reference speed, acceleration, yaw rate, yaw acceleration | | m/s, m/s², rad/s, rad/s² |
| $v_{max}$, $a_{max}$, $a_{lat}$ | speed cap, acceleration limit, lateral acceleration limit | 1.4, 3.0, 1.5 | m/s, m/s², m/s² |

All values live in [robot_params.yaml](../../src/amr_control/config/robot_params.yaml). The motor
constants come from the GA25-370 datasheet (12 V, 280 rpm, 1.7 kgf·cm, 1.3 A), scaled to the
wheel by the team's extra 1:2 gear stage.

## Model

The robot is a differential drive with a caster. The model is the WP02 Newton–Euler model taken
about the axle centre, with the centre of mass a distance $d$ ahead of the axle. Each wheel is
driven by a DC motor:

$$\omega_{R,L} = \frac{v \pm b\Omega/2}{r}, \qquad
M_i = k_t\left(\frac{V_i - k_e\omega_i}{R_a} - I_0\tanh\frac{\omega_i}{\omega_s}\right) - T_{rr}\tanh\frac{\omega_i}{\omega_s}$$

$$\dot v = \frac{(M_R + M_L)/r + m d\,\Omega^2}{m_{eq}}, \qquad
\dot\Omega = \frac{\frac{b}{2r}(M_R - M_L) - m d\, v\,\Omega}{J_{eq}}, \qquad
\dot x = v\cos\psi,\ \dot y = v\sin\psi,\ \dot\psi = \Omega$$

with $m_{eq} = m + 2I_w/r^2$ and $J_{eq} = I_A + m d^2 + I_w b^2/(2r^2)$. The same function
(`robot`) is used as the plant in every simulation, in the feed-forward and in the predictor.

## Linearisation

The error state is $e = [e_y,\ e_\psi,\ e_v,\ e_\Omega]^T$ and the input is $u = [V_R,\ V_L]^T$.
On a straight path at speed $v$, the error dynamics are linear:

$$\dot e = A(v)\,e + B\,u, \quad
A = \begin{bmatrix} 0 & v & 0 & 0\\ 0 & 0 & 0 & 1\\ 0 & 0 & -\frac{c}{r^2 m_{eq}} & 0\\ 0 & 0 & 0 & -\frac{c\,(b/2r)^2 + m d v}{J_{eq}} \end{bmatrix}, \quad
B = \begin{bmatrix} 0 & 0\\ 0 & 0\\ b_v & b_v\\ b_\Omega & -b_\Omega \end{bmatrix}$$

with back-EMF damping $c = 2k_t k_e/R_a$, $b_v = k_t/(R_a r m_{eq})$ and
$b_\Omega = b\,k_t/(2 r R_a J_{eq})$. The speed $v$ appears in $A$ (the lateral error grows with
$v\,e_\psi$), so one gain cannot fit all speeds.

## LQR design and weights

$A$ and $B$ are discretised with a zero-order hold at $T_s$ = 10 ms. The discrete LQR gain $K$
minimises $\sum (e^T Q e + u^T R u)$. Bryson's rule sets the weights from the largest acceptable
value of each quantity:

$$Q = \mathrm{diag}\!\left(\frac{1}{0.01^2}, \frac{1}{(3^\circ)^2}, \frac{1}{0.05^2}, \frac{1}{0.3^2}\right) T_s, \qquad
R = \mathrm{diag}\!\left(\frac{1}{2^2}, \frac{1}{2^2}\right) T_s$$

So the acceptable values are 10 mm lateral error, 3° heading error, 0.05 m/s speed error,
0.3 rad/s yaw-rate error, and 2 V of feedback voltage. The Riccati equation is solved by iteration
to a tolerance of $10^{-13}$. MATLAB and Python use the same code and give the same gains to
$10^{-9}$.

## Gain scheduling

Gains are computed at 6 speeds, $v_G$ = linspace(0.15, max($v_{top}$, 0.4), 6), which gives 0.15 to
1.4 m/s. Between these speeds the gain is interpolated linearly in the reference speed $v_r$. Below
0.15 m/s the lateral column is scaled by $v_r/0.15$, because a robot at rest cannot correct a
sideways error and would only spin. Right-wheel row (the left row has the same $e_v$ entry and
the opposite sign for the others):

| $v$ [m/s] | $K_{e_y}$ [V/m] | $K_{e_\psi}$ [V/rad] | $K_{e_v}$ [V/(m/s)] | $K_{e_\Omega}$ [V/(rad/s)] | largest closed-loop pole |
|---|---|---|---|---|---|
| 0.15 | 128.4 | 28.8 | 22.1 | 5.19 | 0.992 |
| 0.40 | 128.4 | 35.4 | 22.1 | 5.17 | 0.977 |
| 0.65 | 128.5 | 41.5 | 22.1 | 5.14 | 0.959 |
| 0.90 | 128.6 | 47.3 | 22.1 | 5.09 | 0.956 |
| 1.15 | 128.8 | 52.8 | 22.1 | 5.04 | 0.954 |
| 1.40 | 128.9 | 58.2 | 22.1 | 4.99 | 0.952 |

All poles lie inside the unit circle. The gains are generated by one command
(`ros2 run amr_control generate_gains.py`) into
[lqr_gains.yaml](../../src/amr_control/config/lqr_gains.yaml).

## Feed-forward

The feed-forward inverts the model. It computes the voltages that make the nominal robot follow
the reference exactly:

$$S = r\,(m_{eq} a_r - m d\,\Omega_r^2), \quad D = \frac{2r}{b}(J_{eq}\alpha_r + m d\, v_r\Omega_r), \quad
M_{R,L} = \frac{S \pm D}{2} + T_{rr}\tanh\frac{\omega_{R,L}}{\omega_s}$$

$$V^{ff}_{R,L} = R_a\left(\frac{M_{R,L}}{k_t} + I_0\tanh\frac{\omega_{R,L}}{\omega_s}\right) + k_e\,\omega_{R,L}$$

The control law is then

$$U = V^{ff}(v_r, a_r, \Omega_r, \alpha_r) - K(v_r)\,e .$$

The feed-forward does most of the work. The LQR only corrects model errors and disturbances, so
its gains can stay moderate. The reference comes from the path point nearest the robot (searched
from 30 samples behind to 150 ahead, 5 mm spacing), with $\Omega_r = v_r\kappa$,
$a_r = v_r\,dv/ds$ and $\alpha_r = a_r\kappa + v_r^2\,d\kappa/ds$. Because the reference is tied
to the position and not to a clock, the robot never chases a timetable after a disturbance.

## Latency compensation

The camera image is about 50 ms old when it arrives, and a new voltage acts only after $T_{act}$.
The controller therefore computes the command for the state the robot will have **when the
command acts**:

```
time ─────────────────────────────────────────────────────────────────────────►
        t_c                                   t                       t + T_act
        │ image captured                      │ controller step       │ command acts
        │                                     │                       │
        ├── 1) camera pose (y, ψ) at t_c ─────┤                       │
        │   2) dead-reckon with encoder v and  │                       │
        │      IMU Ω samples from t_c to t     │                       │
        │                                     ├── 3) integrate robot() │
        │                                     │   with the commands    │
        │                                     │   already sent ────────┤ → predicted state X_p
```

1. Start from the camera pose at its capture time $t_c$ (the message stamp). Add the camera's lane
   offset to the nearest lane centre, which settles which lane the robot is in.
2. Dead-reckon to the present with the buffered encoder and IMU samples, using the midpoint heading.
3. Integrate the model through $T_{act}$ with the voltages already sent but not yet acting.

If the camera is older than 0.3 s, step 1 starts from the last estimate (pure dead-reckoning).
If it is older than 0.6 s, the robot stops in a controlled way at $a_{max}/2$. x always comes from
odometry, because the camera cannot see it.

## Actuator limits

The protection stage runs after the control law, in this order:

1. **Steering priority.** If one wheel needs more than $V_{bat}$, both voltages are lowered by the
   excess. The difference $V_R - V_L$ (the steering) is kept, and only speed is given up.
2. **Voltage clamp** to $\pm V_{bat}$.
3. **Current band.** $k_e\omega_i - R_a I_{stall} \le V_i \le k_e\omega_i + R_a I_{stall}$, so the motor
   current never exceeds the driver limit of 1.3 A.

Saturation is logged. In the simulations it is active for 0.2–2.3 s of the race: during the start acceleration (both wheels
at full voltage) and during the Task 2 lane changes (steering priority).

## Velocity profile

The speed along the path is limited by the speed cap, by the top wheel speed in curves, and by the
lateral acceleration:

$$v_{lim}(s) = \min\!\left(v_{max},\ \frac{r\,\omega_{max}}{1 + b|\kappa|/2},\ \sqrt{\frac{a_{lat}}{|\kappa|}}\right),
\qquad \omega_{max} = 0.99\,\frac{V_{bat} - R_a(I_0 + T_{rr}/k_t)}{k_e} = 48.7\ \text{rad/s}$$

A forward pass limits the acceleration to $a_{max}$ and to 90 % of what the motors can give at each
speed. A backward pass limits braking to $a_{max}$ and ends at $v = 0$ at the path end (10.8 m).
When WP03 sends a new path, the profile is replanned from the robot's position and current speed.

## Why C1

The WP04 controller study ([Controller_Summary.md](../WP04_Simple/WP04_Simple/Controller_Summary.md),
local reference files) compared a kinematic path follower with a wheel P loop, a classical PI
controller, LQR without feed-forward, fixed-gain LQR with feed-forward, and this controller. All of
them ran on the same model. C1 was the fastest at the same accuracy: lateral error below 0.1 mm.
LQR without feed-forward lagged the speed reference by 0.24 m/s. The latency compensator was added
because the study found that loop delays above about 50 ms made the robot weave. With the
compensator, the offline latency sweep below shows no weave up to 200 ms.

## Results

Full tables are in [RESULTS.md](../results/RESULTS.md). The most important numbers:

| Task | Measured in | Time [s] | Peak $e_y$ [mm] | Tape contacts |
|---|---|---|---|---|
| 1 | MATLAB / offline Python | 7.73 | 0.00 | 0 |
| 1 | Gazebo (3 runs) | 7.65 | 1.31–2.08 | 0 |
| 2 | MATLAB / offline Python | 7.79 | 2.02 | 0 |
| 2 | Gazebo (3 runs) | 7.72 | 9.38–10.43 | 0 |

Offline Python, Task 2 (the MATLAB run is identical):

![Offline Python, task 2](../results/plots/offline_task2.png)

MATLAB and Python closed loop on top of each other (voltage difference $1.5\times10^{-13}$ V):

![Equivalence, task 2](../results/plots/equivalence_task2.png)

Gazebo, Task 2, run 1 (true pose from the simulator):

![Gazebo task 2 run 1](../results/plots/gazebo_task2_run1.png)

Camera delay sweep (offline Python):

![Latency sweep](../results/plots/latency_sweep.png)

In Gazebo the Task 2 error is larger because the encoder reads the speed 0.6 % low. The x estimate
drifts, so each lane change starts slightly late. The hardware kit calibrates the encoder radius
for this reason.

## Limitations

- **Not validated on hardware.** All results are simulations. The bench procedure is in
  [hardware_kit.md](hardware_kit.md).
- **Reference script missing.** `amrSim.m` was not available, so the MATLAB library was rebuilt from
  the specification. `robot`, `feedforward` and `linModel` are identical to `ControllerTest.m`; the
  rest could not be checked against the original.
- **Motor data are datasheet values.** The rotor inertia is unknown and not modelled (only the wheel
  inertia is). There is no thermal model, so motor heating over repeated runs is not predicted.
- **Gear backlash** in the extra 1:2 stage is not modelled. The kit measures it with slow reversals.
- **Real camera latency is unknown.** The simulation assumes 50 ms. The compensator handles larger
  delays if the image stamp is the true capture time.
- **x is from odometry only.** Encoder scale errors become lane-change timing errors (see Results).
- **Compute time.** One Gazebo run under WSL had a 12.7 ms step (period 10 ms). Five overruns in a
  row trigger a controlled stop. Check this on the robot computer.
