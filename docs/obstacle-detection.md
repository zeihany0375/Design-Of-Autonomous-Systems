# B3 LiDAR obstacle detection

The detector reports evidence about the robot-relative straight forward corridor. Planning owns stopping, overtaking and lane selection. A CLEAR corridor does not establish the safety of a complete lane-changing or turning maneuver. The detector uses no camera, course obstacle positions or ground truth at runtime.

## Design decisions

| Decisions | Implementation |
| --- | --- |
| D25–D28 | Keep perception separate from planning and control. Transform polar measurements to the robot frame. Evaluate the physical corridor with lightweight clustering. Leave lane-aware occupancy for integration. |
| D29–D32 | Use independent rectangular footprint limits and lateral margins. Measure clearance from the front face to the closest relevant sampled surface. Keep the observation horizon separate from a planner's maneuver trigger. |
| D33–D37 | Expose CLEAR, BLOCKED and UNKNOWN. Validate message geometry and distinguish returns, no-return and unknown rays. Group contiguous rays by fixed or range-dependent distance, and treat weak evidence as unknown until confirmed. |
| D38–D39 | Confirm strong evidence immediately, weak evidence across two consistent scans and release after three clear scans. Preserve first-ray time and scan metadata. Use one source-time pose for the whole scan. |
| D40–D42 | Keep proposed production messages pending. Provide essential state and distance plus optional cluster evidence via development transport, with explicit freshness and missing-distance semantics. Require relevant ray coverage before CLEAR. |
| D43–D44 | Compare against independent analytic scenes and deterministic errors. Keep plotting and ROS visualization separate from classification. |

## Geometry and evidence

For ray index \(i\), \(\theta_i=\theta_{min}+i\Delta\theta\). A valid measurement \(r_i\) gives \(P_s=(r_i\cos\theta_i,r_i\sin\theta_i,0)\), then \(P_b=R_{bs}P_s+t_{bs}\). Base axes are +x forward, +y left and +z up. The nominal URDF mount is (0.07822, 0, 0.1003) m, with zero roll, pitch and yaw. Nominal B1 scans have 450 rays, 0.8° spacing, 10 Hz and range 0.02–12 m. The node reads actual values and uses source-time TF. The hit plane may miss high or low obstacles. No deskewing or prediction is applied. `time_increment\times(N-1)` is the first-to-last interval when the driver follows the documented per-ray convention. `scan_time` is a separate field.

The readable collision vertices from the chassis and drive wheels give static XY bounds of approximately x=[−0.09123, +0.09308] and y=[−0.10775, +0.10775] m. The caster, camera, IMU and LiDAR STL files contain zero triangles, so full assembly and protrusions cannot be verified from this export. Retain the provisional rectangle x=[−0.12, +0.15], y=[−0.115, +0.115] m. The 0.04 m side margins yield a 0.31 m wide observation corridor in the nominal 0.40 m lane. Measure the physical footprint, protrusions, and allowances before deployment. The 4.00 m horizon starts at the front face, so it ends at base x=4.15 m, consistent with B1 fixtures.

Finite supported hits remain indexed in the original scan. Invalid measurements split clusters. A sampled full circle can join across the angular seam, while a partial scan cannot. The selected gap is \(\min(0.18,0.03+2(2r_{ref}\sin(|\Delta\theta|/2)))\) m, where \(r_{ref}\) is the smaller of the two neighboring ranges. The 0.18 m cap bounds distant joins. Fixed-gap options remain available. Calibration and field measurements are still needed to interpret grouping as object separation.

For each cluster, intersection uses measured points, including footprint overlaps. The detector uses neither the centroid nor bounding-box overlap as occupancy. It does not interpolate between points. Clearance is \(\max(0,x_{nearest}-x_{front})\). Zero indicates contact or a measured point overlapping the footprint. The overlap flag is separate. The centroid and dimensions describe observed surfaces. They do not describe complete objects. Supplementary cluster evidence provides scan indices, point count, nearest sensor range, centroid, observed XY extent, support and any relevant measured surface. Planning can use these observables in later lane-aware work. Per-scan cluster indices carry no tracking identity.

## Coverage, timing and states

Ray–rectangle slab intersections give entry and exit distances for four equal forward bands. A hit proves free distance only before its surface. Behind it is occluded. A documented no-return ray provides free evidence through its range limit. Nonfinite unknowns, ambiguous max-range measurements, zero and out-of-range values provide no free evidence. The detector extends the angular grid of a partial scan with unknown rays, and includes near blind ranges in the coverage checks. The provisional policy requires all relevant ray intersections in each band, no unknown ray gap and a maximum 1.5° angular step. This is discrete sampling, not proof of continuous free space. Intensities are accepted when absent or the same length as ranges and are unused by the classifier.

- `BLOCKED=2` follows a first strong observation (at least three distinct rays in a relevant cluster) or two spatially consistent weak scans. The weak association radius is 0.12 m. Consistency in the robot frame is only a short-term check.
- `CLEAR=1` requires three adequate scans, including at startup. During release from BLOCKED the state remains held BLOCKED, with unavailable distance until a fresh confirmed surface occurs. The third clear scan releases it.
- `UNKNOWN=0` covers inadequate evidence, weak confirmation, invalid or stale input and startup. Coverage failure breaks pending confirmation. An existing blocked latch remains conservative until the clear-release count or reset. Duplicate and reordered stamps do not advance confirmations. Future or stale observations and clock resets invalidate history. At a pause, expiry follows the ROS clock. A stopped simulation clock does not advance the watchdog.

Weak confirmation adds one scan interval nominally (100 ms at 10 Hz), and release adds two (200 ms). At 0.65 m/s these correspond to approximately 65 and 130 mm of travel, excluding acquisition, communication, processing and control. Persistent noise can mimic an obstacle. Transient weak returns never count as free evidence.

## Integration handover

| Item | Integration contract |
| --- | --- |
| Scan | `/scan`, `sensor_msgs/msg/LaserScan`, best-effort volatile depth 5. Confirm frame, source stamp, angle metadata, per-ray timing, measurement noise and no-return encoding. |
| TF and clock | Supply scan-frame to `base_link` TF at the first-ray acquisition stamp. Use a unified ROS clock, with `use_sim_time:=true` and `/clock` for simulation. Treat conflicting source times or missing TF as unavailable. |
| Proposed `/obstacle_info` | Pending shared interface approval. Header preserves source stamp and target frame. `corridor_state`, `distance_valid`, and `nearest_clearance_m` have the semantics above. Future typed output uses NaN for unavailable distance. |
| Development adapter | Opt-in `/b3_dev/obstacle_info` sends reliable volatile depth-five JSON with standard null for unavailable distance. It adds instantaneous state, coverage, overlap and reason. `include_clusters` and `include_timing` add development diagnostics. There is no temporary publisher on `/obstacle_info`. |
| Visualization | Opt-in `publish_debug:=true` sends source-stamped MarkerArray on `/b3_dev/debug_markers`. Blue denotes footprint, green the corridor, red strong relevant points, amber uncertain points, grey other points, purple unknown-ray entries and white the selected surface and state. Each update clears previous markers. |

The configurable watchdog defaults to 0.30 s and emits one UNKNOWN invalidation with the last stamp. Consumers also enforce freshness. An independent wall-time loss policy on the physical vehicle remains to be agreed. The actual LD06 convention is unverified, so default `no_return=unknown`. Set `no_return` to a documented mode only for a verified stream. The mock uses positive infinity as a known no-return ray. The straight corridor gives no verdict for the adjacent lane. Confirm footprint, lateral margin, actual visibility and the sensor-to-control deadline with modeling, simulation and control. See [validation results and reproduction](../validation/b3/README.md).

## Source map

- [Core detector](../src/mct443s_navigation/mct443s_navigation/core/obstacle.py) defines scan validation, ray and cluster geometry, coverage, and temporal confirmation.
- [ROS adapter](../src/mct443s_navigation/mct443s_navigation/obstacle_detection.py) binds scan, TF, clock, watchdog and JSON transport. Field names in the core configuration are also startup ROS parameters.
- [Marker builder](../src/mct443s_navigation/mct443s_navigation/obstacle_debug.py) renders an independent visualization of the latest evidence.
- [Analytic scenes](../src/mct443s_navigation/mct443s_navigation/fixtures/obstacle_cases.py) generate labeled collision surfaces and moving scans. [Offline tests](../src/mct443s_navigation/test/test_obstacle.py) and [bench scripts](../validation/b3/) verify the implementation.

## B3-R1 static refinement

The [static robustness report](../validation/b3_refinement/static/README.md) records D45–D49, resolution and supported-segment experiments, declared uncertainty bounds, and the archived comparison. The production classifier retains point intersection and the existing thresholds. Debug and development geometry can report a nearer unconfirmed measured point separately from the fresh confirmed clearance. Experimental segment crossings, qualification gates and bounds are excluded from the production classifier. Schedule the deskewing investigation after B4 validates time-aligned pose estimates and LD06 ray timing.
