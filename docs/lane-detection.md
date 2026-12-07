# B2 calibrated tape lane detection

The detector reports all supported lanes for the single 10 m course lane and the adjacent-lane layout. The planner chooses which lane to follow. The detector estimates each lane locally from the current camera frame. It uses no map, world position, obstacle locations or target lane input.

## Approved design and implemented parameters

| Decisions | Implementation and rationale |
| --- | --- |
| D01–D02 | Report neighboring boundary pairs in left-to-right order, with coordinates in metres and heading in radians in the robot frame. |
| D03–D06 | Accept mono8, BGR8, and ROS RGB8 converted to BGR8. Use OpenCV grayscale and an image-height ROI from 8% to the bottom. The B1 camera projects useful distant tape near row 80 of a 480-row frame, so a lower-half crop discards it. Threshold at grayscale 100, between clean tape at 18 and floor at 235 on the 8-bit fixtures. Optional square opening and closing default to zero because a 3 px trial removed support from thin distant stripes. |
| D07–D08 | Find external contours on the mask. Require at least 12 px², then sample the midpoint of each contiguous row within the contour. Skip rows clipped at image sides. This produces one centerline per stripe. Reject shapes that fail the ground fit or have median measured thickness above 2.2 times the nominal tape width. An offline Otsu trial recovered a dim scene and lost an unevenly lit one. The fixed threshold remains the default. |
| D09 | Project only the measured points directly to the configured flat floor. Reject invalid camera models, nearly horizontal rays, intersections behind the camera and points outside 0.18–1.8 m forward. The wrapper undistorts raw `plumb_bob` or `rational_polynomial` images once when nonzero coefficients are present. Use a raw image and matching calibration. Cropped or binned inputs and other distortion models are outside the current adapter. |
| D10 | Fit a straight line with ordinary least squares. Average projected samples in 0.045 m forward bins before fitting so dense near samples have less leverage. Require four occupied bins, at least 0.16 m of support, and at most 0.015 m RMS lateral residual. Retain the raw support count, interval and residual. No robust fitter is needed to meet the clean-fixture targets. |
| D11 | Order stripes by lateral position and pair consecutive compatible stripes. Use nominal perpendicular width 0.40 m with 0.055 m tolerance, heading difference at most 0.12 rad, and at least 0.08 m common support. Require the lookahead within that support or at most 0.06 m beyond it. This permits a shared stripe and separate pairs when the intervening gap does not itself match the lane-width rule. |
| D12 | Use a provisional 1.1 m lookahead, configurable as a node parameter. It retains full clean-fixture performance and recovers the second lane in the between-lanes fixture. |
| D13 | Every reported boundary is observed. A single stripe without a supported partner produces no lane. The camera alone cannot associate a lone stripe with a specific lane during a transition. Short fragments may independently support a fit near the lookahead. There is no temporal inference or fragment merging. |
| D14 | Score availability and physical errors against independent fixture geometry, compare lookaheads and calibration perturbations, benchmark core and overlay separately, and test the ROS pipeline across processes. |

The camera origin and mounting pitch derive from the existing URDF. The B1 camera model remains 640 × 480 at 60° horizontal field of view, with a provisional 15.5 mm base height over the floor and optical origin 60.242 mm above it. Camera model, actual height, focal length and distortion require hardware confirmation. Tape width defaults to 0.019 m pending measurement. The course specifies 0.40 m lane width. The default measures it between tape centers. Set `width_convention=inner_edges` to use 0.40 m plus one tape width as center spacing.

## Geometry

For an undistorted pixel \(p=[u,v,1]^T\), let \(K\) be the intrinsic matrix with focal lengths \(f_x,f_y\) and principal point \(c_x,c_y\). The camera optical ray is \(r_o=K^{-1}p\). The base ray is \(r_b=R_{bo}r_o\), where \(R_{bo}\) maps optical right, down and forward into the base frame. The camera origin is \(t_b\) and the floor is at \(z_f\).

\[
\lambda=(z_f-t_{b,z})/r_{b,z}, \qquad P_b=t_b+\lambda r_b
\]

The fit minimizes \(\sum_i (y_i-mx_i-b)^2\) on mean ground coordinates per occupied bin. For lines left and right at \(x_L\), let \(m_c=(m_l+m_r)/2\). Compare \((y_l(x_L)-y_r(x_L))/\sqrt{1+m_c^2}\) with nominal width, and compare \(|\arctan(m_l)-\arctan(m_r)|\) with the heading tolerance. The lateral and heading outputs are

\[
e_y=y_c(x_L)=(y_l(x_L)+y_r(x_L))/2, \qquad e_\psi=\operatorname{atan2}(m_c,1).
\]

Positive lateral error puts the lane center to the left of robot forward at the lookahead. Positive heading error means the lane tangent is counterclockwise from forward. The lateral output is defined at the lookahead. On an angled lane it differs from the cross-track error at the robot origin.

Lab 3 supplies the lens and camera-frame model. Localization Lab 2 supplies the rigid frame transformation and TF conventions. Lab 1 supplies the typed ROS publishers and subscribers. The independent fixtures isolate these operations from Harmonic bridge behavior.

## ROS adapter and coordination

The installed `lane_detection` executable pairs per-frame image and CameraInfo timestamps exactly using depth-5 sensor QoS. It requests the source-time optical transform into the configured `base_frame`. The default maximum age is 0.25 s. The watchdog invalidates stale geometry once using the original source stamp. Invalid calibration and missing TF produce empty invalid geometry. Clock jumps clear queued pairs and the previous timestamp. A stream with no synchronized pairs at startup produces no geometry. Consumers still need to enforce source-stamp freshness. Debug overlays use source stamps and optical frames and are drawn in the rectified view when undistortion is needed. Disable overlays with `publish_debug:=false`.

Planning and control approval for the shared message package is still pending. Confirm the proposed contract, lane width convention, 1.1 m lookahead, required staleness limit and handling when the adjacent lane is out of view. Confirm the physical camera calibration, mounting, floor reference, camera bridge QoS and source-time TF with simulation/modeling. Middleware, discovery range and domain must be agreed during integration. Independent domain 91 is scoped to bench tests. The missing `rosdep` utility remains documented in B1.

See [validation and reproduction](../validation/b2/README.md) and the [interface proposal](perception-interfaces.md).
