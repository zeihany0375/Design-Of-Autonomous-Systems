# Motion recordings | MCT443s

The transferable file is `evidence/recordings/MCT443s-motion.tar.gz`. Unpack it into a new directory on Ubuntu 24.04 with Jazzy and the ROS bag Python bindings installed. All analysis is offline. The included Python sources are the ones used for this trial. From the extracted directory run

```bash
source /opt/ros/jazzy/setup.bash
export OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$PWD/src/mct443s_navigation${PYTHONPATH:+:$PYTHONPATH}"
sha256sum -c SHA256SUMS
ros2 bag info handover/straight-443-reference/bag
python3 validation/b4/gazebo_motion.py capture-check handover/straight-443-reference
python3 validation/b4/gazebo_motion.py identify refit handover/straight-44?-*
python3 validation/b4/gazebo_motion.py replay comparison handover/straight-901-disturbed --fit refit/fit.json
```

From the live workspace the same trial directories are under `evidence/raw/handover`. Use `source setup_integration.bash` and replace the handover prefix accordingly. Avoid playing recorded commands into any live robot domain.

## Trial design

- Each pair uses the same nominal sensor settings, 600 counts/revolution and seed. Six straight pairs span 0.5 m (445 and 446), 1 m (443 and 444), and 2 m (447 and 448). Curved and rotation pairs use 443. The held-out straight trial uses 901. Do not mix trajectories for a single fit.
- Reference uses stock contact. Disturbed uses Gazebo WheelSlip with lateral and longitudinal compliance 2.0 and 4.6 N reference load per drive wheel. This is a severe, repeatable sensitivity test. Contact-induced mean error dominates.
- Straight uses 0.25 m/s, rotation uses 1 rad/s and curve uses 0.20 m/s with 0.5 rad/s. Targets use mean absolute wheel travel. Rotation, curve and held-out targets are 1 m. Command duration is used only for these controlled tests. M2 calibrates first. Camera and scan are disabled in the empty-world experiments.
- `bag/` is MCAP with /clock, /joint_states, /imu/data, /cmd_vel, /odom including pose and twist covariance, and /perception/diagnostics. Empty rendered-sensor channels are expected. `gazebo_perception.yaml` and `metadata.json` are the effective settings and run provenance.
- `truth.csv` contains independent Gazebo model pose, quaternion and planar yaw at the axle. Its world coordinates use metres and radians. Use unwrapped yaw increments for rotation. The B4 reader aligns to wheel stamps and expresses truth in local odom. `delivery.csv` stores acquisition, latest observer clock, ordered bag time and host monotonic receipt time in nanoseconds. For unstamped Twist use the observer clock. Bag time is the running maximum of observer clock and acquisition to avoid replaying future data. Wall time measures transport performance only.
- The common bag window starts at simulation time 0.5 s to exclude discovery and initial ground impact. Full truth brackets that window. Motion starts near 5.05 s. No motion samples were filled or interpolated into sensor streams. The exporter verifies exact sensor spacing, truth coverage, odometry matches, gyro brackets and replay continuity. `check.json` records each result.
- `pilot/` and `heldout/` contain the matched fit and comparison. This was the original severe-slip pilot with k = 0. The six straight pairs give a pilot slope of 3.33 × 10⁻⁶ m. The bootstrap interval includes zero, with only two repeats per distance. On seed 901, M2 position RMSE stays at 0.377 m and horizontal coverage at 44.8% under both fits. Severe slip causes systematic displacement error. The follow-up random-patch study below supplies the new simulation coefficient.
- Under the original severe stress settings, seed 443 the stationary gate never accumulated two seconds. The longest contiguous gyro and gravity pass was about 0.59 s. Removing just the initial 0.05 rad/s yaw bias gave a valid pose after 4.58 s in matched replay. A live stationary repeat with that override also calibrated. The revised stress profile calibrated across 64 synthetic seeds and live Task 1 and Task 2 with seed 443 using the existing safety gates.

The repository scripts `validation/live.py`, `validation/collect.bash`, `validation/extend_motion.bash` and `validation/handover.py` regenerate recordings. See `run_simulation.txt`. Original startup recordings remain in the local workspace for debugging.

## Random contact study and selected simulation coefficient

The archive now also includes `handover/patches/` with 21 recordings. Each of the three distances (0.5, 1, 2 m) uses three paired nominal-noise references and disturbed runs. The independent test seeds are 902, 903 and 904. During controlled straight movement, a seeded Bernoulli draw selects every 0.25 m commanded-travel patch. The probability of low traction is 0.25 and the active unitless WheelSlip compliance is 0.5 on both contacts. The other patches command zero compliance. The command acknowledgement and independent truth time are recorded in each metadata file. Gazebo Sim Harmonic implements this through the blocking [wheel slip service](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/user_commands/UserCommands.cc#L616-L619). The ROS recorder continues processing callbacks during the request.

Reproduce the new fit from the extracted archive with the same environment as above.

```bash
python3 validation/b4/gazebo_motion.py identify patch-refit handover/patches/straight-4??-*
python3 validation/b4/gazebo_motion.py replay patch-comparison handover/patches/straight-90?-disturbed --fit patch-refit/fit.json
```

The measured reference-subtracted coefficient is 0.004333312980244574 m. The paired bootstrap interval is [0.00006218, 0.00471361] m. The simulation default now uses this coefficient with team authorization. The existing M2 equations and the shared navigation/hardware configuration are retained. The motion variance multiplies absolute wheel travel. Both wheels encounter a common patch and their errors can be correlated. The three pairs per distance and irregular sample variances limit generalization.

Held-out M2 position RMSE was 25.41 mm under either coefficient. Mean terminal normalized estimation error squared was 463.75 at k = 0 and 6.73 after fitting. Average horizontal coverage was 85.23% and 85.90%, respectively. The fitted covariance improves consistency under these contacts. Its coverage remains below 95%, and signed residual means remain negative. Use further data from representative hardware surfaces for a hardware-wide calibration.
