from pathlib import Path
from unittest import TestCase


REPO_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "launch" / "sn15_vision_nav.launch.py"
OAKD_CONFIG = REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "config" / "oakd_pro.yaml"
VSLAM_CONFIG = REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "config" / "isaac_vslam.yaml"


class RosLaunchConfigTests(TestCase):
    def test_launch_stages_oak_vslam_and_nav2_startup(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('DeclareLaunchArgument("oak_startup_delay_s"', launch_text)
        self.assertIn('DeclareLaunchArgument("vslam_startup_delay_s"', launch_text)
        self.assertIn('DeclareLaunchArgument("require_cuda"', launch_text)
        self.assertIn("OpaqueFunction(function=_cuda_preflight)", launch_text)
        self.assertLess(launch_text.index("safety_gate,"), launch_text.index("drive_bridge,"))
        self.assertIn("starting OAK-D driver", launch_text)
        self.assertIn("starting Isaac ROS VSLAM and VSLAM gate", launch_text)
        self.assertIn("safety gate is already running; starting Nav2, mission, recorder, and RViz", launch_text)
        self.assertIn("sn15_navigation_supervisor", launch_text)
        self.assertIn("nav2,\n                                    navigation_supervisor,\n                                    round_trip_mission,", launch_text)

    def test_visual_slam_container_exit_shuts_down_launch(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn("target_action=visual_slam", launch_text)
        self.assertIn("visual_slam_launch_container exited", launch_text)
        self.assertIn('Shutdown(reason="visual_slam_launch_container exited")', launch_text)

    def test_oak_rgbd_sync_is_tuned_below_frame_period(self) -> None:
        config_text = OAKD_CONFIG.read_text()

        self.assertIn("i_fps: 15.0", config_text)
        self.assertIn("i_sync_threshold: 60", config_text)
        self.assertIn("i_sync_attempts: 20", config_text)

    def test_navigation_launch_reduces_optional_rgb_bandwidth_by_default(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('DeclareLaunchArgument("oak_enable_color", default_value="False")', launch_text)
        self.assertIn('"enable_color": oak_enable_color', launch_text)
        self.assertIn('DeclareLaunchArgument("oak_enable_pointcloud", default_value="False")', launch_text)
        self.assertIn('"pointcloud.enable": oak_enable_pointcloud', launch_text)
        self.assertIn('"rgb_camera.color_profile": "320,200,5"', launch_text)
        self.assertIn('DeclareLaunchArgument("recorder_record_images", default_value="False")', launch_text)

    def test_navigation_uses_depth_image_scan_projection(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('package="depthimage_to_laserscan"', launch_text)
        self.assertIn('("depth", "/oak/stereo/image_raw")', launch_text)
        self.assertIn('("depth_camera_info", "/oak/stereo/camera_info")', launch_text)
        self.assertIn('"output_frame": "oak_rgb_camera_frame"', launch_text)
        self.assertIn('"perception_timeout_s": 0.75', launch_text)

    def test_isaac_vslam_uses_installed_parameter_names(self) -> None:
        config_text = VSLAM_CONFIG.read_text()

        self.assertIn("enable_imu_fusion: false", config_text)
        self.assertIn("enable_image_denoising: false", config_text)
        self.assertIn("sync_matching_threshold_ms: 8.0", config_text)
        self.assertNotIn("denoise_input_images", config_text)
