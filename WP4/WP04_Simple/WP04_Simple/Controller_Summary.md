# WP04 controller – summary

**Selected controller: dynamic feed-forward + gain-scheduled discrete LQR, with a curvature-aware velocity profile.**
Run `ControllerTest.m` to test it on the robot model (errors, velocity, URDF animation).

## 1. What it does

```
path (quintic lane changes) ─► velocity profile v(s) ─► reference at the robot's position on the path
                                                              │
                                                 e = [e_y  e_ψ  e_v  e_Ω]
                                                              │
        U = [V_R; V_L] = U_ff(v, a, Ω, Ω̇)  −  K(v_ref) · e  ─► robot (motors + dynamics)
```

1. **Path.** Lane change `y = y0 + d(10ξ³ − 15ξ⁴ + 6ξ⁵)`, `ξ = (x − x_start)/L`. Position, heading and curvature
   are continuous. Gives ψ_ref, κ_ref and dκ/ds.
2. **Velocity profile.** `v ≤ min(v_max, r·ω_max/(1 + B|κ|/2), √(a_lat/|κ|))`, then forward/backward passes with
   `a_max`. By default the robot cruises at its **maximum speed** (ω_max at full battery voltage, 0.77 m/s at
   10.6 V) and slows only where the path bends.
3. **Reference.** Taken at the robot's nearest point on the path, not from a clock, so the robot never "chases"
   a time schedule after a disturbance. `Ω_ref = vκ`, `a_ref = v dv/ds`, `Ω̇_ref = aκ + v² dκ/ds`.
4. **Errors.** e_y = sideways distance from the path (left +), e_ψ = heading error, e_v, e_Ω = speed errors.
5. **Feed-forward.** The inverse robot model gives the voltages that produce the reference motion: the torque
   for mass/inertia and the COM-offset coupling, plus friction and back-EMF. This does most of the work.
6. **LQR feedback.** Corrects what feed-forward misses. Linear error model, Bryson weights (allowed 10 mm,
   3°, 0.05 m/s, 0.3 rad/s; 2 V of feedback), discretised at 100 Hz (`c2d` + `dlqr`).
7. **Steering priority.** If a correction needs more voltage than the battery has, both wheel voltages are
   lowered by the excess. The difference V_R − V_L (the steering) is kept, and only a little speed is given up
   for that moment. That is why no voltage needs to be held in reserve, and the robot can run at full speed.
8. **Gain scheduling.** Gains computed at 0.2 / 0.4 / 0.6 m/s and interpolated with v_ref. Below 0.2 m/s the
   lateral gain fades to zero, because the robot cannot correct sideways error while standing still.

## 2. Why this controller (vs. the alternatives tested)

Same robot model and same tests (reference engine; Task 2 also confirmed in Simulink):

| Controller | Task 1 time | Task 2 time | Lateral error | Comment |
|---|---|---|---|---|
| WP02 path follower (kinematic + wheel P loop) | 20.37 s | 20.51 s | ~0.3 mm peak | works, slower |
| Classical PI (heading/lateral + wheel PI) | 20.16 s | 20.29 s | ~0.3 mm peak | works, needs tuning |
| LQR without feed-forward | not finished in 30 s | 39.6 s | ~2.7 mm peak | speed lags 0.24 m/s: proportional only |
| LQR + feed-forward (fixed gain) | 20.16 s | 20.31 s | 0.05 mm | accurate |
| **Selected: scheduled LQR + FF + curvature-aware profile** | **16.88 s** | **16.99 s** | **< 0.1 mm** | fastest, same accuracy |

The C1–C4 rows use a fixed 0.5 m/s cruise speed; the selected controller cruises at 0.6 m/s on straights. Part of
its time advantage comes from that speed setting, not from the controller structure alone.

**Robustness** (selected controller, 41 single-condition tests + 20 random combined runs): all completed with no
collision and no boundary violation. The cases covered were: initial offset up to ±8 cm or ±15°; mass ±20 %;
inertia ±30 %; motor mismatch up to 20 %; friction 50–150 %; battery down to 10 V; position noise up to 10 mm;
heading noise up to 2°; pushes; sensor dropouts up to 200 ms. Worst true lateral error was about 3 mm, apart from
the initial-offset tests.

**Limits found:**
* Loop delay must stay below ≈ 50 ms. At 100 ms the motors saturate and the robot weaves. Measure the real
  camera → motor delay.
* A ±8 cm start offset costs one tape touch while recovering.
* The motor model is an estimate (12 V, 280 rpm, 0.196 N m treated as stall torque, 10.6 V usable). It sets the
  top speed of ≈ 0.77 m/s. Measure the battery voltage, stall current and winding resistance to confirm;
  `Vbat` is in section 2 of the script.

**Update:** the comparison table above was run at 0.5–0.6 m/s with a 20 % voltage reserve. With steering priority
and full speed, the selected controller does **Task 1 in 13.2 s and Task 2 in 13.4 s** (peak lateral error 0.05 mm).
The robustness tests above were run with the earlier 0.6 m/s / 20 % reserve settings and have not been repeated
at full speed.

**Gear ratio:** `v_top_goal = 1.4` makes the script choose the extra gear stage G for that top speed (wheel speed
× G, torque ÷ G). The velocity profile limits acceleration to what the geared motors can give, and the LQR gains
are scheduled up to the top speed. Set `v_top_goal = NaN` to keep the original 1:21.3 gearbox.

**Motor = GA25-370, 12 V, 280 rpm (1:21.3), supplier datasheet.** No-load 282 rpm / 0.05 A, stall 2.5 kgf·cm /
1.5 A, max-efficiency (continuous) 0.5 kgf·cm. This gives R_a = 8 Ω, k_t = 0.169 N·m/A, k_e = 0.393 V·s/rad at the
output; the model reproduces the datasheet's max-efficiency point. With 10.6 V usable:

| Setup | Total gear ratio | Top speed | Task 1 / Task 2 | Peak torque needed | RMS torque needed |
|---|---|---|---|---|---|
| Original gearbox | 1:21.3 | 0.83 m/s | – / 12.6 s | 1.23 kgf·cm | 0.10 kgf·cm |
| Extra stage for 1.4 m/s (G = 1.71) | 1:12.5 | 1.40 m/s | 7.78 s / 7.98 s | 1.41 kgf·cm | 0.25 kgf·cm |

Available torque at the GA25-370 shaft: stall 2.21 kgf·cm at 10.6 V, continuous 0.50 kgf·cm. Both cases stay
inside the motor's torque-speed limit. The RMS torque is below the continuous rating, so the motor will not
overheat. The script's **Torque** figure shows this: the required torque points sit under the motor line,
plotted at the original motor shaft (speed ÷ G, torque × G). If your measured motor values differ, change
`mot.*` in section 2.

## Gear-ratio sweep (`GearSweep.m`)

15 total ratios from 1:5 to 1:30, both tasks, GA25-370 datasheet motor, 10.6 V. Limits: acceleration 3 m/s²
(tyre grip), speed ≤ 1.5 m/s (camera), motor current ≤ stall current (1.5 A, as a driver would limit it).

| Ratio | Top speed | Task 1 | Task 2 | Total | RMS current |
|---|---|---|---|---|---|
| 1:5 | 1.50 | 7.15 | 7.20 | 14.35 | 0.52 A |
| 1:8 | 1.50 | 7.00 | 7.05 | 14.05 | 0.39 A |
| 1:10 | 1.50 | 6.98 | 7.03 | **14.01** | 0.32 A |
| **1:11** | 1.50 | 6.98 | 7.05 | **14.03** | **0.29 A** |
| 1:12 | 1.46 | 7.18 | 7.38 | 14.56 | 0.27 A |
| 1:14 | 1.25 | 8.23 | 8.41 | 16.64 | 0.21 A |
| 1:16 | 1.10 | 9.30 | 9.48 | 18.78 | 0.17 A |
| 1:21.3 (original) | 0.83 | 12.21 | 12.41 | 24.62 | 0.12 A |
| 1:30 | 0.59 | 17.05 | 17.33 | 34.38 | 0.08 A |

* **Below 1:11** the robot already hits the 1.5 m/s camera limit, so a lower ratio only removes torque. The time
  stays flat and then gets worse (1:5: weaker acceleration, more current).
* **Above 1:12** the motor's top speed falls below 1.5 m/s and the time rises quickly.
* **Recommended: 1:11** (extra stage G = 1.94 on the 1:21.3 gearbox, about 545 rpm no-load at 12 V). It is
  within 0.02 s of the fastest (1:10), with the most torque reserve and the lowest current of the fast group:
  RMS 0.29 A, below the datasheet's 0.35 A loaded current, and peak 1.32 A, below the 1.5 A stall current.
  This is now the default in `ControllerTest.m`.
* **Compared with the original 1:21.3 gearbox**, both tasks together take 24.6 s, against 14.0 s with 1:11 (−43 %).
* If the camera limit were removed, the best ratio would move lower; that case was not run.

## 3. Test it (`ControllerTest.m`)

Change only section 1: `scenario` ('task1' / 'task2'), `v_max`, `y0_offset`, `psi0_deg`, `useFF`.
The script prints the finish time and the RMS/peak lateral and heading errors. It plots path, lateral error,
heading error, velocity (reference vs robot) and motor voltages, then animates the URDF robot.

Checked results of this script (full speed, steering priority): Task 2 in 13.43 s, peak lateral error 0.05 mm;
Task 1 in 13.22 s. Starting 5 cm off with 10° heading, it recovers with a 51 mm peak (the initial offset) and
finishes in 13.45 s.
