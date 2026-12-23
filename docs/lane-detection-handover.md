# B2 lane detection validation and integration handover

B2 is independently implemented and validated. Final system acceptance is pending integration. The detector reports all supported lanes for the single 10 m lane and adjacent-lane course layouts. It provides local geometry for planning and control. Planning selects the target lane and control generates motion commands.

## Approved production configuration and pipeline

The node matches each raw image and CameraInfo by acquisition stamp and resolves the optical-to-base transform at that time. It converts supported mono8, BGR8 or RGB8 images to grayscale for processing. When raw calibration supplies supported nonzero distortion coefficients, the measured tape points are corrected for it. The image itself is not rectified, because its black edges would join with the tape. The core crops the useful floor region, applies fixed inverse thresholding, finds separate tape contours and samples one centerline per stripe. It projects these samples to the floor, fits boundary lines, rejects unsupported fits, and pairs neighboring boundaries by physical width, heading and common support. It reports supported lanes and optionally renders a debug image.

| Decisions | Approved approach |
| --- | --- |
| D01–D06 | Report all usable lanes in metric robot coordinates. Use grayscale, a configurable floor ROI, fixed inverse thresholding, and configurable morphology disabled by default. |
| D07–D11 | Extract one centerline per tape contour. Evaluate alternatives against measured failures. Use direct ground projection, least-squares fitting and physical criteria for neighboring boundary pairs. |
| D12–D14 | Evaluate lookahead against visibility and accuracy. Permit missing-boundary inference only with reliable association. The current implementation reports observed pairs and leaves ambiguous lone stripes invalid. Verify count, accuracy, robustness, timing and ROS communication. |
| D15–D19 | Keep fixed thresholding as the reference. Compare Otsu, adaptive and conditional methods through the same geometry pipeline. Prefer the simplest method meeting the measured requirements. |
| D20–D24 | Profile before optimizing. Measure latency and throughput separately, quantify debug cost, check freshness and backlog, and preserve geometry, calibration, stamps, frames and invalid-result semantics. |

The retained defaults are threshold **100**, lookahead **1.10 m**, and **disabled morphology**. Threshold 100 separates nominal tape from floor. Keeping morphology off preserves thin distant tape. The 1.10 m default covers the clean cases and the original between-lanes fixture. The 8%-to-bottom ROI and 0.18–1.80 m projection range retain the useful floor at the provisional low camera mount. The detector uses 0.045 m forward bins to balance dense near samples with sparse distant samples, a nominal 0.40 m center-to-center lane width, and 0.019 m tape width. The existing fit and pairing gates, 0.06 m extrapolation limit, depth-five exact synchronization and sensor queues, and 250 ms stale timeout remain in effect. [Detailed settings and rationale](lane-detection.md)

### Geometry and conventions

The body frame uses +x forward, +y left, +z up. The optical frame uses +x right, +y down, +z forward. For a rectified pixel \(p=[u,v,1]^T\), intrinsic matrix \(K\), optical-to-base rotation \(R_{bo}\), base-frame camera origin \(t_b\), and floor height \(z_f\):

\[
r_o=K^{-1}p,\qquad r_b=R_{bo}r_o,\qquad
\lambda=\frac{z_f-t_{b,z}}{r_{b,z}},\qquad P_b=t_b+\lambda r_b.
\]

Valid intersections enter a fit minimizing \(\sum_i(y_i-mx_i-b)^2\) over forward-bin means. At lookahead \(x_L\), each fitted boundary gives \(y_j(x_L)=m_j x_L+b_j\). With \(m_c=(m_l+m_r)/2\), pairing compares perpendicular spacing \((y_l-y_r)/\sqrt{1+m_c^2}\) with the configured width and checks heading agreement and shared support. The outputs are

\[
e_y=\frac{y_l(x_L)+y_r(x_L)}{2},\qquad e_\psi=\operatorname{atan2}(m_c,1).
\]

Positive lateral error puts the center left of the forward axis at the lookahead. Positive heading means the lane tangent points counterclockwise from forward. Lateral position at the lookahead can differ from the cross-track error at the robot origin.

## Evidence and deployment limits

| Study | Independently validated result |
| --- | --- |
| [B2 baseline](../validation/b2/README.md) | Seven of seven clean lanes. Maximum boundary error 5.90 mm, center error 2.95 mm and heading error 0.086°, within 30 mm, 30 mm and 3°. Empty floor and a lone stripe were rejected. The installed ROS pipeline passed cross-process checks. |
| [B2-R1 visibility and calibration](../validation/b2_refinement/lookahead/README.md) | With the nominal camera, 1.55 m increased correct transition lanes from 90/126 to 108/126 and both-lane coverage from 27/63 to 45/63 poses. It missed the short track-end fixture. The hypothetical 70°/120 mm camera reached 124/126 lanes. A +0.25° pitch error reduced correct counts from 115 to 29 of 133 at 1.55 m, compared with 97 to 55 at 1.10 m. |
| [B2-R2 lighting](../validation/b2_refinement/lighting/README.md) | Fixed 40 increased held-out detections from 24/46 to 34/46, recovered the archived dim lane and preserved the uneven-light lane with zero false positives in the tested sets. It lost some contrast and noise cases. Selected adaptive methods exceeded the 33.3 ms core P95 budget on the test host. |
| [B2-R3 performance](../validation/b2_refinement/performance/README.md) | All 12,664 published frames produced a geometry response, with minimum traced processing retention 99.89%. The 30 Hz debug-off baseline had 10.30 ms core P95 and 15.34 ms source-to-geometry P95 with a dedicated subscriber. The multi-topic smoke observer measured 44.01 ms P95. No progressive backlog was observed. |

Threshold **40** and lookahead **1.55 m** remain experimental alternatives for review with physical data. Evidence uses flat, locally straight tape and provisional pinhole geometry. Lighting, occlusion and clutter are synthetic. Two lanes may physically exist while only one pair is supported. Longitudinal coverage at track end and performance under clock steps remain limited. There is no temporal boundary inference or target-lane selection in the current implementation.

## Integration handover

### Member A inputs

| Default topic | Required contract |
| --- | --- |
| `/camera/image_raw` | `sensor_msgs/msg/Image`, mono8/BGR8/RGB8, acquisition stamp and camera optical frame. |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` per frame with the **identical stamp**, same optical frame and dimensions, finite intrinsics and matching distortion. The current adapter supports full-resolution raw images with no distortion or supported plumb-bob/rational-polynomial calibration. Cropped or binned images require adapter review. |
| `/tf` and `/tf_static` | Provide a transform from the image optical frame to configured `base_frame` (default `base_link`) available at the acquisition stamp. Use the optical rotation as well as the measured mount translation. Set the floor reference consistently. |
| `/clock` | Use a single authoritative simulation clock. Set `use_sim_time:=true` consistently during simulation, including producers and consumers. Provide acquisition stamps from that clock. Preserve source stamps through the bridge. |

Camera subscriptions use best-effort volatile keep-last 5. The exact synchronizer buffers five messages per stream. Check publisher QoS compatibility. A one-time CameraInfo publication does not satisfy the current exact synchronization path. Old or invalid stamps and unavailable TF invalidate the observation. Backward time-jump handling clears synchronizer state, but bridge and host clock behavior still require integration validation.

### Planning and control outputs

The proposed `/lane_info` production message is **pending planning and control approval**. The proposal carries a source-stamped `Header` in `base_link`, `valid`, `lookahead_m` and a left-to-right array of lane estimates. Each lane contains `left_y_m`, `right_y_m`, `center_y_m`, `heading_error_rad`, `left_observed` and `right_observed`. Valid means at least one supported pair. Invalid means an empty array. Both flags are observed for currently reported lanes. Lanes describe relative geometry and do not supply persistent lane IDs. [Full output proposal](perception-interfaces.md)

The opt-in `/b2_dev/lane_info` adapter sends JSON in `std_msgs/msg/String`, reliable volatile depth 5, and includes a development-only reason. It defaults off. Use it for bench checks while the production message remains pending. The watchdog emits a single invalid transition after expiry using the old source stamp. Consumers must enforce freshness independently. A node that has never received a synchronized pair may publish no geometry.

An omitted adjacent lane means insufficient observation. It supplies no evidence that the adjacent lane is clear or absent. At track end, declining support can leave an invalid result. There is no end-of-track event. Agree separately on planner behavior for partial visibility, invalid geometry and track end, and on the acceptable sensor-to-control deadline.

`/lane_debug/image` publishes BGR8 overlays with the source stamp and optical frame, best-effort volatile depth 1. Where needed, overlays use the rectified view. Use `publish_debug:=false` during routine control tests and enable it for inspection. Parameters `threshold` and `lookahead_m` allow explicit experimental overrides.

## Open integration tasks

| Owners | Outstanding verification |
| --- | --- |
| Member A and modeling | Measure actual camera intrinsics and extrinsics and confirm the physical tape-width convention. Validate the Gazebo camera bridge, paired stamps and optical TF. Exercise simulation clock resets, pauses and host-clock discontinuities. |
| Member A and perception | Verify complete adjacent-lane availability over the agreed operating poses, run real-camera lighting trials, measure Raspberry Pi timing, and resolve the known mock publisher shutdown race. |
| Planning and control with Member B | Approve the production lane geometry message. Agree on final sensor-to-control latency, missing-lane and track-end behavior. Validate closed-loop single-lane following and lane switching. |

## Source map and commands

- [Lane core](../src/mct443s_navigation/mct443s_navigation/core/lane.py) contains preprocessing, ground projection, fit, pairing and result structures.
- [ROS node](../src/mct443s_navigation/mct443s_navigation/lane_detection.py) handles exact pairing, calibration and TF, timestamps, staleness and optional benchmark tracing.
- [Debug renderer](../src/mct443s_navigation/mct443s_navigation/lane_debug.py) and [development adapter](../src/mct443s_navigation/mct443s_navigation/lane_transport.py) provide inspection outputs.
- [Fixtures](../src/mct443s_navigation/mct443s_navigation/fixtures) provide independent inputs and expected geometry.

Build and run from the repository root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mct443s_navigation
source install/local_setup.bash
ros2 run mct443s_navigation lane_detection --ros-args \
  -p use_sim_time:=true -p publish_debug:=false
```

For an independent B1 mock check, set these variables in both sourced shells. Run the mock in one shell and the lane node in the other.

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 run mct443s_navigation b1_sensor_mock --ros-args -p camera_scene:=two_lanes
```

```bash
ros2 run mct443s_navigation lane_detection --ros-args \
  -p image_topic:=/b1_mock/camera/image_raw -p info_topic:=/b1_mock/camera/camera_info \
  -p base_frame:=b1_mock/base_link -p publish_development_geometry:=true
# In a third shell with the same bench settings
ros2 topic echo /b2_dev/lane_info
```

Domain 91 is for the independent bench. Coordinate middleware, domain and clock settings during integration. Reproduce the offline regression suite from the repository root.

```bash
export PYTHONPATH="$PWD:$PWD/src/mct443s_navigation"
export OPENBLAS_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/mct443s_navigation/test \
  validation/b2_refinement/lookahead/test_experiment.py \
  validation/b2_refinement/lighting/test_lighting.py \
  validation/b2_refinement/performance/test_performance.py
```

The linked experiment reports provide the commands to regenerate their individual evidence. B2-F changes documentation only.

Finalization regression on 8 December 2026 **passed all 43 offline tests**. Production source, camera configuration and archived validation artifacts matched the reviewed commit. The ROS, timing and geometry results above are from the linked B2 evidence.

## Confirmed physical camera

The selected module is the official Raspberry Pi Camera Module V2 with the Sony IMX219. The nominal manufacturer horizontal FOV is 62.2°. The provisional physical processing mode is 640 × 480 at 30 FPS. The B2 regression still uses synthetic 60° horizontal FOV, its existing intrinsics and URDF-derived extrinsics, threshold 100, 1.10 m lookahead and disabled morphology. Measure the effective field of view, intrinsics, principal point, distortion and mounting for the selected physical mode before using its calibration. [Manufacturer specifications](https://www.raspberrypi.com/documentation/accessories/camera.html#hardware-specifications) · [B5 characterization checklist](../validation/b5/HANDOVER.md#physical-camera-calibration-checklist)
