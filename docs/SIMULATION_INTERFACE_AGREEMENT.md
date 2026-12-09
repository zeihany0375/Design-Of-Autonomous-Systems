# Member A and Member B interface agreement

**Status: pending joint review.** Proposed topics and frames are configuration defaults. Member A's actual mapping awaits an identified revision and observed runtime evidence.

| Required agreement | Proposed configuration | Actual Member A configuration | Status | Verification | Owner |
| --- | --- | --- | --- | --- | --- |
| URDF revision and base frame | Agreed robot-description revision, `base_link` | Unverified | Pending | Record commit and inspect TF tree | A |
| Camera optical frame | Driver calibration and image share one right/down/forward optical frame | Unverified | Pending | Check headers and source-time optical TF | A + B |
| Camera mount and calibration | Reviewed synthetic extrinsics and 640 × 480, 30 Hz, 60° fixture. Supply matching CameraInfo for simulator | Unverified | Pending | Compare simulated mount and calibration with selected capture profile | A + B |
| Camera topics | `/camera/image_raw` and `/camera/camera_info` | Unverified | Pending | Check exact stamp pairing, dimensions and encoding | A |
| LiDAR frame and topic | Sensor-defined frame, `/scan`, valid base transform | Unverified | Pending | Observe frame and source-time TF | A |
| Scan metadata and no-return behavior | Match min/max, signed increment, ray order and timing. Use UNKNOWN for unverified no-return | Unverified | Pending | Inspect LaserScan and compare with simulator ray semantics | A + B |
| IMU frame and topic | Sensor-defined frame and `/imu/data`, valid base transform | Unverified | Pending | Verify axes, gravity, covariance and orientation availability | A + B |
| Driven wheel names and signs | `Left_Wheel_Joint` (−1), `Right_Wheel_Joint` (+1) | Unverified | Pending | Test named forward motion and confirm units and wrapping | A + B |
| Joint feedback | `/joint_states`, positions in rad | Unverified | Pending | Check arrays, timestamps and feedback source | A |
| Clock source and node settings | One simulator bridge on `/clock`, consistent `use_sim_time:=true` | Unverified | Pending | Inspect publishers/parameters and pause/reset results | A + B |
| Sensor rates | Camera 30 Hz, scan 10 Hz, encoder 50 Hz and IMU 100 Hz provisional | Unverified | Pending | Measure stamp progression and actual receipt rates | A + B |
| QoS and DDS | Sensor subscribers best-effort volatile depth 5. Agree on transport, domain and discovery | Unverified | Pending | Compare offered/requested QoS using the checker | A + B |
| Robot-state publication | One agreed authority for robot and sensor transforms | Unverified | Pending | Inspect `/tf_static`, `/tf` and publishers | A |
| Odometry topic and dynamic TF | Estimate `/perception/odom`. Enable B4 odom-to-base TF after ownership approval | Unverified | Pending | Confirm distinct topics and a single authority for the shared edge | A + B |
| Ground truth | Separate evaluation pose and optional reference path | Unverified | Pending | Confirm the operational subscription graph excludes evaluation topics | A + B |
| Reset and calibration | Quiesce feeds, restore clock and TF, reset or restart M2, calibrate stationary for two seconds | Unverified | Pending | Check recovery, valid history and output stamps | A + B |
| Runtime and consumer contracts | Jazzy/Gazebo bridge on verified host. Planning/control approve message, deadlines and validity policies | Unverified | Pending | Repeat synchronized and sustained tests and agree downstream handling | A + B + planning/control |

## Remote compatibility review

The GitHub head inventory contained `main` at `b3bd63b2dccd5436af8760fcaead6bf180a5b3c6` and `feature/perception-estimation` at the B5-R1 starting baseline. Member A's current simulation implementation was unavailable for review.

The archived `main` URDF defines `base_link`, both driven joint names and the expected opposing axes. It provides fixed `Camera_Link`, `IMU_Link` and `LiDAR_Link` mounts. The file has no optical-frame joint, sensor plugins or bridge definitions. Confirm the optical transform and actual sensor outputs from the integration description. Its legacy Gazebo launch uses ROS 1 tools and an empty world. The Jazzy simulation and bringup packages on `main` install placeholder configuration, launch and world directories and declare only the ament CMake build dependency. There is no current SDF or world, sensor configuration, bridge mapping or Jazzy launch graph in those directories to compare.

The available CAD export supports review of geometry names and wheel axes. Verification of sensor plugins, bridge mappings, stamped topic behavior, TF ownership, reset and dependencies remains pending on the current Member A revision. [Simulation integration guide](SIMULATION_INTEGRATION.md)
