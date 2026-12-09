"""Generate configuration inventory from reviewed source defaults."""
from dataclasses import asdict
import json
from pathlib import Path

from mct443s_navigation.core.estimation import Settings
from mct443s_navigation.core.kinematics import Geometry
from mct443s_navigation.core.lane import LaneConfig
from mct443s_navigation.core.obstacle import Config
from world import CALIBRATION, FRAMES, KINDS, RATES, RIG


def manifest():
    return dict(
        starting_commit="e58e2eed6cc6e0791ad4b0e4acffcb75cdaf8434",
        reviewed=dict(b2=asdict(LaneConfig()),b3=asdict(Config()),b4=asdict(Settings()),
                      wheel_geometry=asdict(Geometry()),camera_stale_s=.250,
                      estimator_time_s=dict(gyro_bracket=.025,alignment=.020,encoder_freshness=.100,
                                            imu_freshness=.050,history_duration=2.,history_gap=.040)),
        sources=dict(reviewed="mct443s_navigation/core and reviewed ROS adapters",
                     synthetic="fixtures/model.py plus B5 replay quantization and noise",
                     mounting="exported URDF and nominal wheel mesh geometry",
                     calibration="B1/B2 synthetic camera intrinsics only"),
        synthetic=dict(rig=asdict(RIG),camera_intrinsic_matrix=CALIBRATION.tolist(),
                       camera_distortion=[0.]*5,sensor_rates_hz=RATES,scan_rays=450,
                       gyro_yaw_bias_radps=.018,frame_names=FRAMES,input_topics=KINDS,
                       no_return="Unknown in regular B3. S05 diagnostic option uses known-free synthetic positive infinity."),
        experimental=dict(lane_threshold=40,lane_lookahead_m=1.55,deskew="offline only",
                          automatic_sensor_switching=False,relative_covariance="unqualified"),
        physical=dict(camera=dict(identity="Official Raspberry Pi Camera Module V2",sensor="Sony IMX219",
            identity_status="confirmed by project hardware selection",
            nominal_manufacturer=dict(megapixels=8,sensor_resolution_px=[3280,2464],horizontal_fov_deg=62.2,
                vertical_fov_deg=48.8,focal_length_mm=3.04,aperture="F/2.0",pixel_pitch_um=1.12,
                sensor_area_mm=[3.68,2.76],focus="adjustable manual",interface="CSI",
                approximate_module_dimensions_mm=[25,24,9]),
            provisional_processing=dict(resolution_px=[640,480],fps=30),
            pending=["Raspberry Pi camera-driver configuration and selected crop and scaling mode",
                     "effective capture-mode FOV", "camera intrinsic matrix including principal point",
                     "lens distortion coefficients", "physical mounting height, pitch, yaw and roll",
                     "focus adjustment", "exposure and gain behavior", "actual acquisition frequency",
                     "source timestamp semantics and image acquisition and delivery latency",
                     "physical lighting robustness"],
            manufacturer="https://www.raspberrypi.com/documentation/accessories/camera.html#hardware-specifications",
            supplier="https://www.ram-e-shop.com/ar/shop/rpi-v2-camera-raspberry-pi-camera-module-v2-official-8-mp-hd-imx219-official-6887"),
            other_pending=["LD06 scan semantics and mount","wheel radii and track under load","encoder resolution and wrapping",
                           "IMU axes and noise","Raspberry Pi CPU, thermal and latency measurements"]),
        integration_pending=["shared message approval","topic and frame ownership","clock and middleware agreement",
                             "stale and unknown response","latency budget"])


if __name__=="__main__":
    (Path(__file__).parent/"config/hardware_and_baseline.json").write_text(json.dumps(manifest(),indent=2)+"\n")
