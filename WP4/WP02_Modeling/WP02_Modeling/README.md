# WP02 – Mathematical modeling (MCT443s AMR)

Differential-drive model of the robot (rear-wheel drive, front caster), following
*Kinematics, Dynamics and Stability* plus the agreed corrections.

## Files
| File | What it is |
|---|---|
| `Parameter.m` | Robot, motor and sensor-rate parameters (values marked `TODO` still need checking). |
| `RobotModel.m` | Kinematics, dynamics, limits, Task 1/Task 2 simulation and the results GUI. |

## Run
```matlab
RobotModel            % GUI: outputs table + 6 graphs (MATLAB R2020b or newer)
M = RobotModel('run') % no GUI: prints the outputs
```
Change values in `Parameter.m`, then press **Run model**.

## Model
* **Kinematics** – V_A = r(ωR+ωL)/2 and ω = θ̇ = r(ωR−ωL)/b. The body frame at the rear-axle midpoint A
  has x forward and y left. The COM position in the world frame is (x_A + d cos θ, y_A + d sin θ).
* **COM offset** – d = P.L1 is the signed offset from A, positive forward. The COM has body-frame sideways
  velocity d·ω. The Newton–Euler equations give the coupling terms below.
  m·v̇ = F_R + F_L + m·d·ω²   and   (I_A + m·d²)·ω̇ = (b/2)(F_R − F_L) − m·d·v·ω.
* **Dynamics (wheel form)** – A·ω̇R + B·ω̇L = M_R − KωR + (r/2)m·d·ω² − (r/b)m·d·v·ω,
  B·ω̇R + A·ω̇L = M_L − KωL + (r/2)m·d·ω² + (r/b)m·d·v·ω; A, B from the notes, I_A about the COM (URDF).
* **Support triangle** – the right wheel, left wheel and caster are at (0, −b/2), (0, +b/2) and (L, 0), respectively.
  With COM accelerations a_x = v̇ − d·ω² and a_y = d·ω̇ + v·ω, the wheel loads are
  N_front = m(g·d − h·a_x)/L, N_right = (m·g − N_front)/2 + m·h·a_y/b and
  N_left = (m·g − N_front)/2 − m·h·a_y/b. Tipping begins when any load reaches zero. At a_x = 0, the lateral
  tipping threshold is |a_y| = g·b·(L − d)/(2·h·L).
* **Drive-wheel grip** – each rear wheel must satisfy hypot(F_xi, F_yi) ≤ μ·N_i. The ideal caster supplies only a normal
  force. The two drive wheels share the total side force m·a_y in proportion to the lateral capacity remaining after
  each wheel provides its longitudinal force. The model evaluates these forces and loads for the proposed torques at
  the start of each integration step and limits the torques before updating the speeds.
* **Motor** – one motor per wheel, so the wheel torque limit = motor torque (no /2), up to the no-load speed.
* **Angular limits** – `M.lim.omega` is the steady spin rate with a_x = −d·ω² and F_xi = m·a_x/2, subject to
  load transfer, grip and the motor torque available at that speed. `M.lim.alpha` is the spin acceleration from rest,
  where a_y = d·ω̇ and the wheels supply opposing longitudinal forces. The per-step calculation handles combined
  demands during the turn. The reported 0.5 m radius tipping and grip speeds use steady circular motion.
* **Sensor speed limits** – camera/IMU: v_max = (distance per reading) × rate. LiDAR: it must see the obstacle and the robot
  must stop in time: v·t_lag + v²/(2a) ≤ detection range − stop distance, t_lag = confirm scans/rate + delay.
* **Task 2** – cruise → stop before the obstacle → turn 90° in place → move one lane (0.40 m) → turn back → continue.

The task logs report `NRight`, `NLeft` and `NF` for the three wheels, `FR` and `FL` for longitudinal forces,
`FyRight` and `FyLeft` for lateral forces, and `gripRight` and `gripLeft` for friction-circle use. `NR` is the
combined rear load, `NI` is the lighter rear-wheel load, and `grip` is the higher of the two grip ratios. Each row
contains the contact forces used in that step and the pose and speeds at the end of that step.

## Task 2 lane-change simulation – `LaneChangeSim.m`
```matlab
LaneChangeSim             % GUI: 3D animation + graphs (MATLAB; also runs in Octave)
R = LaneChangeSim('run')  % no GUI: simulates both strategies and prints the results
```
* **Path** (rear-axle midpoint): straight in the lane centre, then a smooth lane change
  y(x) = y₀ + Δy·(10s³ − 15s⁴ + 6s⁵), s = (x − x_start)/X, Δy = ±0.40 m. It starts and ends straight with zero
  curvature; peak heading = atan(1.875·Δy/X), peak curvature ≈ 5.77·Δy/X².
* **Speed along the path** – outer wheel v(1 + 1.3·b|κ|/2) ≤ v_top, grip v|κ| ≤ 0.9·ω_max(v) (friction circles,
  three wheel loads, COM offset), yaw acceleration, then accel/brake limits that share grip with cornering.
* **Strategies** (switch in the GUI): *early* starts as soon as the LiDAR confirms the obstacle (`P.sensor.lidarRange`),
  *late* waits until it is `P.lane.lateTrigger` away. Both end `P.lane.margin` before the obstacle; the return lane
  change starts once the robot rear is `P.lane.margin` past obstacle 1.
* **Robot dynamics** – the same functions as `RobotModel.m`, copied unchanged at the end of the file (keep in sync).
* **Path follower** – planned speed, plus turn rate ω = v·κ − kY·v·e_y − kθ·sin(e_θ). It gives up forward speed first when the
  outer wheel reaches top speed. It is only there so the dynamic model can follow the path; it is not a WP04 controller.
* **3D view** – loads a `.urdf` (with STL meshes) found in the project folder or set in `P.vis.urdf`; otherwise draws
  a simple 3D robot from `Parameter.m`.
* **Outputs** – completion time, lane-change equations and numbers, tape touches (outer / middle line), closest
  approach to each obstacle, grip use, wheel loads, path error; graphs of wheel torque, speed, heading, yaw rate,
  grip use and path error with a time cursor that follows the animation.
