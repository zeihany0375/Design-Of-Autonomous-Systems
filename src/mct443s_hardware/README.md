# Stationary IMX219 vision bench

Run on one host with the robot secured and the motor supply disconnected. The launch starts exactly three processes, the camera, a static optical transform publisher and the existing [B2 lane detector](../../docs/lane-detection-handover.md). It starts no controller, motor interface, robot state publisher, simulation clock or sensor mock. Stop other camera and TF owners first. The launch cannot disable separately running motor drivers.

The Pi was offline during development. Picamera2/libcamera is a **candidate** backend. Check the target OS and camera stack below before deployment. Nothing here sets the physical intrinsics, effective FOV or mount from Gazebo or the manufacturer's nominal optics.

## Build

Run Bash from the repository root. The tested environment uses ROS 2 Jazzy, system Python and colcon. On a prepared ROS installation with an initialized rosdep database, install missing dependencies if needed.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/mct443s_navigation src/mct443s_hardware --ignore-src -r -y
colcon build --base-paths src --packages-up-to mct443s_hardware --symlink-install
```

In **every terminal**, including the one used for the checker, run the following from the root. Use the same ROS installation and Python interpreter throughout. If Jazzy is installed elsewhere, source that setup file.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=91 OPENBLAS_NUM_THREADS=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/mct443s_hardware/config/bench_shm.xml"
export BENCH="$HOME/.ros/mct443s"
mkdir -p "$BENCH"
```

The included Fast DDS 2.x profile uses **shared memory only** with 16 MiB per participant. Check `df -h /dev/shm`. Keep all processes on this host, under the same user. No external ROS daemon is needed for the launch or checker. Use `--no-daemon` for discovery commands if a daemon uses different settings. This profile is specific to the bench.

## Qualify the Pi before capture

Run these on the Pi. The OS and ROS bindings need to support Picamera2 and libcamera in the same Python environment. The build and offline tests have no Pi driver dependency.

```bash
cat /etc/os-release
uname -m
ls -l /dev/video* /dev/media*
command -v rpicam-hello && rpicam-hello --list-cameras
command -v libcamera-hello && libcamera-hello --list-cameras
command -v v4l2-ctl && v4l2-ctl --list-devices
python3 -c 'import rclpy, cv_bridge, cv2, libcamera, picamera2'
ros2 run mct443s_hardware camera_probe > "$BENCH/probe.txt" 2>&1
echo "probe exit $?"
cat "$BENCH/probe.txt"
```

On Raspberry Pi OS with a compatible ROS Python installation, if the distribution package is available but missing, run `sudo apt install python3-picamera2` and repeat the probe. See the [Picamera2 installation notes](https://github.com/raspberrypi/picamera2#installation). If the installed OS exposes another camera stack, preserve the inventory and adapt [capture.py](mct443s_hardware/capture.py) before continuing. A generic video device alone does not establish CSI support. Probe exit 2 means blocked. Verify the model is IMX219, its index, supported modes, control ranges and permissions.

## Acquire and fit physical calibration

1. Copy the settings once. The defaults request 640 x 480 at 30 Hz with auto exposure. Edit the local copy for the detected camera index or another mode. For manual exposure set `auto_exposure: false`, `exposure_us` to a positive integer within one frame period and `analogue_gain` to a positive float within the reported range. Restart after changes. Record actual frame duration, exposure, gain, crop, sensor mode and scaling from the camera logs. Check channel order against a color target. Set and lock focus at lane distances before calibration.

```bash
cp -n src/mct443s_hardware/config/{camera,mount}.yaml "$BENCH/"
ros2 run mct443s_hardware vision_camera --ros-args \
  --params-file "$BENCH/camera.yaml" -p collect_calibration:=true
```

2. Leave that process running in terminal A. In terminal B collect 20-30 distinct, sharp views of a rigid flat chessboard. Keep the robot still and move the board. Fill the center, corners and edges with varied distances and tilts around both axes. Keep the full pattern visible. Press Enter once per pose, then q and Enter. Use a new folder for each mode and calibration run. Stop terminal A with Ctrl+C afterwards.

```bash
ros2 run mct443s_hardware calibrate_vision collect "$BENCH/poses"
```

3. Fit the PNGs. The example is a **9 by 6 inner-corner** board with **0.024 m** squares. Substitute your counted columns and rows and measured square side. Check print scale in both directions. The solver requires ten detected boards and creates a new file without overwriting existing results.

```bash
ros2 run mct443s_hardware calibrate_vision fit "$BENCH/poses" \
  --corners 9 6 --square-m 0.024 --output "$BENCH/imx219.yaml"
```

The output records raw image dimensions, K (fx, fy, cx, cy in pixels), five plumb-bob coefficients (k1, k2, p1, p2, k3), overall and per-view reprojection RMS in pixels, and horizontal and vertical FOV in degrees. FOV is the angle between undistorted opposite edge rays through the principal point. Inspect high-error views and repeat with independent poses. Check repeatability and compare projected points against surveyed floor marks. RMS is an in-sample fit measure. Recalibrate after changing optics, focus, mode, crop or scaling, even if the output size stays the same. Size mismatches are rejected automatically.

4. Measure the optical center relative to the footprint origin on a level floor under normal loading. Edit the six null values in the local mount file.

```bash
nano "$BENCH/mount.yaml"
```

`xyz_m` is forward, left and up in metres. Height must be positive. `rpy_deg` describes the forward/left/up camera **body** relative to the footprint. Use fixed-axis roll about X, pitch about Y (positive nose down), yaw about Z (positive left). The launch composes that rotation with the optical convention (right, down, forward). Do not enter an additional optical rotation. Verify height and pitch with floor marks at multiple distances on both sides.

## Run and inspect

After calibration, use the default paths for `imx219.yaml` and `mount.yaml` in the bench directory. This command uses the local capture settings too.

```bash
ros2 launch mct443s_hardware vision_bench.launch.py \
  camera_config:="$BENCH/camera.yaml" calibration:="$BENCH/imx219.yaml" mount:="$BENCH/mount.yaml"
```

With unchanged packaged capture settings, `ros2 launch mct443s_hardware vision_bench.launch.py` suffices. Missing calibration or mount values stop the launch. Only the explicit collection mode publishes uncalibrated CameraInfo (K zero). All nodes use `use_sim_time:=false`. The B2 profile retains threshold 100, 1.10 m lookahead, 0.40 m tape-center spacing and 0.019 m tape width. Verify the track matches. The launch overrides `base_frame` to `base_footprint` and `floor_z` to 0.0. B2 undistorts the raw pixels once.

| Topic | Payload and use |
| --- | --- |
| `/camera/image_raw` | sensor_msgs/Image, bgr8, sensor-data QoS |
| `/camera/camera_info` | sensor_msgs/CameraInfo, same size, optical frame and stamp on every image, sensor-data QoS |
| `/b2_dev/lane_info` | std_msgs/String, reliable JSON with base-frame geometry and source stamp |
| `/lane_debug/image` | sensor_msgs/Image, best-effort bgr8 overlay in camera_optical_frame |
| `/tf_static` | base_footprint to camera_optical_frame |

Both camera messages use the same request's [libcamera SensorTimestamp](https://docs.libcamera.org/v0.8.0/public-api/namespacelibcamera_1_1controls.html) converted from CLOCK_BOOTTIME to Unix wall time. Confirm the driver time base and acquisition delay on the Pi. Missing, future or non-increasing timestamps stop capture. Avoid clock steps. The camera holds one pending frame and replaces it on overrun.

Use additional sourced terminals as needed. On a graphical host with rqt_image_view installed, select `/lane_debug/image` with best-effort reliability. Stop the viewer for repeatable timing measurements.

```bash
ros2 run tf2_ros tf2_echo base_footprint camera_optical_frame
ros2 topic echo /b2_dev/lane_info --once
ros2 run rqt_image_view rqt_image_view
```

## Measure each stationary trial

Run the source-tree checker from the repository root. It imports [the integration checker](../../validation/integration/check_inputs.py) for payload, QoS, stream and pairing checks. It needs only the two camera streams, TF and the B2 outputs. Use one file per pose, lighting condition and repeat. Start after the stream settles.

```bash
python3 -m src.mct443s_hardware.scripts.check_vision --seconds 10 --size 640 480 --fps 30
```

For accuracy, mark the footprint origin and its forward axis on the floor. Measure the signed centerline y at two known x stations using tape centers. Positive y is left. Calculate slope `(y2-y1)/(x2-x1)`, angle `atan(slope)` in degrees and `y0 = y1 - slope*x1`. The checker projects this line to the **reported lookahead** using `y0 + lookahead_m*tan(angle)`. A left-shifted robot parallel to the lane has a negative y0. Positive angle means the lane points left relative to the robot. Keep truth out of the detector and TF.

These are example inputs. Substitute surveyed values, including any small heading offset. Supply one `--reference Y0_M DEG` for each expected lane, **left to right at lookahead**. Select only pairs expected to be supported. Use `--expect-empty` for deliberate negatives.

```bash
set -o pipefail
python3 -m src.mct443s_hardware.scripts.check_vision --seconds 10 --reference 0 0 | tee "$BENCH/center.json"
python3 -m src.mct443s_hardware.scripts.check_vision --reference -0.05 0 | tee "$BENCH/left.json"
python3 -m src.mct443s_hardware.scripts.check_vision --reference 0.05 0 | tee "$BENCH/right.json"
python3 -m src.mct443s_hardware.scripts.check_vision --reference 0 -5 | tee "$BENCH/yaw.json"
python3 -m src.mct443s_hardware.scripts.check_vision --reference 0.20 0 --reference -0.20 0 | tee "$BENCH/two.json"
python3 -m src.mct443s_hardware.scripts.check_vision --expect-empty | tee "$BENCH/lone-stripe.json"
```

| Trial | Setup and expectation |
| --- | --- |
| Straight and displaced | One lane, centered, then move the chassis by hand about 5 and 10 cm each way. Re-measure at each stop. Expect one supported lane and correct sign. |
| Heading | Repeat at about -10, -5, 0, +5 and +10 degrees. Record actual angles and offsets. Check the center at lookahead. |
| Adjacent lanes | Three stripes, first straddle the shared stripe, then center in each lane. Record both-lane coverage separately from visible-pair accuracy. |
| Lighting | Repeat the same surveyed pose under bright, dim, uneven light, side shadow, glare and a shadow crossing each stripe. Note exposure, gain, transition settling and false positives. |
| Obscuration | Mask short segments, then an entire boundary. A single remaining stripe or empty floor should yield invalid geometry with no lanes. |
| Track end | Position the end well beyond, near and well before 1.10 m. Record where common support is lost. B2 permits 0.06 m extrapolation and emits no track-end event. |
| Missing or stale | With the launch stopped, the checker should return BLOCKED. Run the offline smoke below to stop requests during observation and then supply frames 350 ms old. Expect one watchdog invalidation after the 250 ms timeout and rejection of delayed pairs. Never unplug a powered CSI ribbon. |

Repeat each trial at least three times and keep a log of measured positions, lighting, settings and source revision. For a physical stream-interruption test, use a separate bench terminal and the **vision_camera PID printed by this launch**. Run the checker for 15 seconds, wait for live frames, then pause that process for one second during the window. Observe the stale message on `/b2_dev/lane_info` and confirm fresh pairs resume.

```bash
read -rp "vision_camera PID from the bench launch: " camera_pid
if [[ "$camera_pid" =~ ^[1-9][0-9]*$ && "$(ps -p "$camera_pid" -o comm=)" == vision_camera ]]; then
  (trap 'kill -CONT "$camera_pid"' EXIT; kill -STOP "$camera_pid" && sleep 1)
fi
```

The checker exits 0 for PASS, 1 for FAIL and 2 for BLOCKED. Without references, PASS covers transport and processing only. A visible-lane trial requires the correct count on every paired frame, maximum absolute center error at most **3 cm** and heading error at most **3 degrees**. Inspect valid frames, reasons and missing results alongside error maxima. The negative test expects no supported pair. Watchdog notifications reuse the last stamp and are counted separately.

- The checker warms up discovery for one second, uses a common acquisition window and drains for 0.5 s. Compare source and receipt Hz with requested FPS. Missing frames are estimated from rounded inter-image gaps in nominal frame periods. Timestamp gaps can reflect jitter, capture loss or DDS loss. Unmatched messages and missing geometry are counted separately.
- The report checks TF at every observed image stamp, pairing, frame names, dimensions, calibration, QoS compatibility, freshness and matching overlay availability. Latency is acquisition to geometry subscriber arrival including ROS transport, reported as median, P95 and maximum. It includes invalid responses. No control deadline is implied by the 250 ms input freshness check.
- Transport failure, time gaps, missing TF, stale inputs or a missed accuracy target warrant investigation. Archive the JSON even for failed runs. A missed adjacent pair alone cannot prove the lane is absent.

## Reproduce offline checks

Run with the build and terminal setup above, with physical publishers stopped. The launch smoke injects a test-only Picamera2 stand-in and temporary B1 calibration in a child process on domain 92. No test driver or fixture profile is installed in the bench.

```bash
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/lookahead/test_experiment.py \
  validation/b2_refinement/lighting/test_lighting.py \
  validation/b2_refinement/performance/test_performance.py \
  src/mct443s_hardware/test validation/integration/test_integration.py
python3 validation/b2/ros_smoke.py
python3 src/mct443s_hardware/test/bench_smoke.py
```

### Execution record

Based on `main` at `9052f0f`, Ubuntu 24.04 WSL2 x86-64, ROS 2 Jazzy. All timing below uses synthetic images.

| Check | Observed result |
| --- | --- |
| Build and installed launch arguments | Both packages built. Camera settings, mount and calibration arguments resolved. |
| Offline regression | 106 passed, including 93 navigation and B2 refinement tests, 8 integration tests and 5 hardware tests including synthetic chessboard fitting. |
| Calibration collection | The installed collection CLI captured a 640 x 480 PNG from the uncalibrated test driver. |
| Existing B2 ROS smoke | Passed geometry, debug, stale invalidation, bad calibration, missing TF and malformed image checks. |
| Bench transport | Initial default Fast DDS trial lost images (31 images for 88 CameraInfo messages in one run). With the included shared-memory profile, 87/87 pairs, TF lookups, overlays and valid centered results in 3 s, 29.23 Hz, zero estimated gaps, 24.33 ms P95 to geometry. |
| Fault injection | No publishers returned BLOCKED. Pausing the test driver yielded one stale watchdog. All 88 artificially delayed frames were rejected. |
| Hardware | WSL probe reported no accessible IMX219. Pi OS, drivers and real camera have **not been tested**. |

Still required on the assembled robot are sensor identification and stack qualification, focus and exposure checks, calibration repeatability, mounting survey, actual frame timing and drop rates, thermal behavior, and all physical track trials against measured references. Keep the results with the [B5 characterization checklist](../../validation/b5/HANDOVER.md#physical-camera-calibration-checklist).
