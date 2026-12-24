# WP4 discussion package

| Folder | What is in it |
|---|---|
| `MATLAB/1_Robot_Model_and_Controller/` | `AMR_RobotModel.slx`: 3D robot (Simscape Multibody) driven by controller C1. `RobotParameters.mlx`: all parameters |
| `MATLAB/2_Tests/` | gear ratio test, controller test, controller comparison |
| `Gazebo/` | ROS 2 packages (`src/`) and the numbered scripts (`run/`) |
| `Results/MATLAB/`, `Results/Gazebo/` | plots and numbers, listed in [Results/README.md](Results/README.md) |

Controller C1 = feed-forward + scheduled LQR + latency compensator.

## Show the robot moving (MATLAB)

1. Open `MATLAB/1_Robot_Model_and_Controller/RobotParameters.mlx`, set `task` (1 = straight lane, 2 = two obstacles), press Run.
2. Open `AMR_RobotModel.slx` and press Run. The 3D view opens in Mechanics Explorer.
   Opening the model also runs the live script, so step 1 is only needed to change something.

Needs Simulink, Simscape and Simscape Multibody.

**If the 3D view says "Your connection is not private":** AVG is scanning MATLAB's own local connection (`https://127.0.0.1`)
and replacing its certificate. In AVG open Menu > Settings > General > Exceptions > Add exception > Website / Domain,
add `127.0.0.1`, then restart MATLAB.

**Sensor errors, Kalman filter and lane check** are off by default. Switch them on at the top of
`MATLAB/1_Robot_Model_and_Controller/lib/localizationSettings.m`, or for one session with `sl_opt.ekf = true` (also
`sensor_errors`, `camera_loss`, `lane_check`) after opening the model. The file marks which values are assumed.

## Tests (MATLAB)

Open a file in `MATLAB/2_Tests/` and press Run.

| File | Test |
|---|---|
| `GearSweep.m` | which total gear ratio is fastest |
| `ControllerTest.m` | feed-forward + scheduled LQR, **no** delays and **no** latency compensator, own motor values |
| `CompareControllers.m` | LQR only, FF + fixed LQR, FF + scheduled LQR, full C1; then camera delay with and without the compensator |
| `CompareFilter.m` | C1 with sensor errors, without and with the Kalman filter; check that the other lane is free |
| `RunAllTests.m` | runs everything and saves the numbers in `Results/MATLAB` |

## Gazebo

See [Gazebo/README.md](Gazebo/README.md).

## Which parameters each side uses

| | MATLAB model and comparison | `ControllerTest.m`, `GearSweep.m` | Gazebo |
|---|---|---|---|
| Mass | 1.8 kg | 1.8 kg | 1.8 kg |
| Track width | 0.26 m | 0.26 m | 0.26 m |
| Motor stall | 1.7 kgf cm, 1.3 A | 2.5 kgf cm, 1.5 A | 1.7 kgf cm, 1.3 A |

The Simulink model and Gazebo use the same robot and the same controller gains. `ControllerTest.m` and `GearSweep.m`
keep their own motor values.
One difference from the original controller: in `lib/c1Protect.m` (MATLAB only) the robot counts as stopped
within 6 cm of the path end, so the Simscape robot does not creep after it stops.
