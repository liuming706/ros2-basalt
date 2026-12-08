# Copyright 2026 Caio Mauro
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Caio Mauro nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


"""Release-facing tests for checked-in launch and configuration assets."""

import importlib.util
import json
import re
import subprocess
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def _load_json(path: Path):
    with path.open(encoding="utf-8") as stream:
        return json.load(stream)


def test_example_calibrations_have_consistent_stereo_layout():
    calibration_paths = sorted((PACKAGE_ROOT / "config").glob("*_calib.json"))
    assert calibration_paths

    for path in calibration_paths:
        calibration = _load_json(path)["value0"]
        transforms = calibration["T_imu_cam"]
        intrinsics = calibration["intrinsics"]
        resolutions = calibration["resolution"]

        assert len(transforms) == len(intrinsics) == len(resolutions) == 2
        assert transforms[0] != transforms[1]
        assert calibration["imu_update_rate"] > 0.0
        for width, height in resolutions:
            assert width > 0 and height > 0
        for model in intrinsics:
            values = model["intrinsics"]
            assert values["fx"] > 0.0 and values["fy"] > 0.0


def test_example_vio_configs_have_bounded_estimator_history():
    config_paths = sorted((PACKAGE_ROOT / "config").glob("*_config.json"))
    assert config_paths

    for path in config_paths:
        config = _load_json(path)["value0"]
        assert config["config.vio_max_states"] > 0
        assert config["config.vio_max_kfs"] >= config["config.vio_max_states"]
        assert isinstance(config["config.vio_use_lm"], bool)


def test_launch_description_exposes_core_sensor_contract():
    from launch.actions import DeclareLaunchArgument

    launch_path = PACKAGE_ROOT / "launch" / "basalt_node.launch.py"
    spec = importlib.util.spec_from_file_location("basalt_wrapper_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)

    description = module.generate_launch_description()
    argument_names = {
        entity.name
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert {
        "left_image_topic",
        "right_image_topic",
        "imu_topic",
        "calib_path",
        "config_path",
        "input_mode",
        "bag_uri",
        "max_pending_imu_inputs",
        "max_pending_image_inputs",
        "health_max_speed_mps",
        "imu_startup_calibration_enabled",
    } <= argument_names


def test_dependency_bootstrap_script_has_valid_shell_syntax():
    subprocess.run(
        ["bash", "-n", str(PACKAGE_ROOT / "scripts" / "setup_basalt.sh")],
        check=True,
    )


def test_basalt_integration_patch_is_present_and_well_formed():
    patch = PACKAGE_ROOT / "patches" / "basalt_ros2_compat.patch"
    content = patch.read_text(encoding="utf-8")
    assert content.startswith("diff --git ")
    assert "Finished VIOFilter before first IMU" in content

    core_patch = PACKAGE_ROOT / "patches" / "basalt_ros2_core.patch"
    core_content = core_patch.read_text(encoding="utf-8")
    assert core_content.startswith("diff --git ")
    assert "BASALT_BUILD_ROS2_WRAPPER_CORE_ONLY" in core_content
    assert "src/vi_estimator/nfr_mapper.cpp" in core_content


def test_basalt_bias_priors_target_the_correct_state_blocks():
    patch = PACKAGE_ROOT / "patches" / "basalt_ros2_compat.patch"
    content = patch.read_text(encoding="utf-8")

    # PoseVelBiasState increments store gyro bias at offset 9 and
    # accelerometer bias at offset 12. This guards against swapping the two
    # independent initialization weights in either marginalization mode.
    assert re.search(
        r"^[ +]\s+.*segment<3>\(12\).*\n"
        r"^[ +]\s+.*vio_init_ba_weight.*$",
        content,
        re.MULTILINE,
    )
    assert re.search(
        r"^[ +]\s+.*segment<3>\(9\).*\n"
        r"^[ +]\s+.*vio_init_bg_weight.*$",
        content,
        re.MULTILINE,
    )


def test_startup_imu_bias_is_estimated_in_calibrated_domain():
    source = (PACKAGE_ROOT / "src" / "imu_pipeline.cpp").read_text(encoding="utf-8")
    for sensor in ("gyro", "accel"):
        calibrate = source.index(
            f"{sensor} = calib_.calib_{sensor}_bias.getCalibrated({sensor});"
        )
        accumulate = source.index(f"imu_startup_{sensor}_sum_ += {sensor};")
        subtract = source.index(f"{sensor} -= imu_startup_{sensor}_bias_;")
        invert = source.index(
            f"{sensor} = calib_.calib_{sensor}_bias.invertCalibration({sensor});"
        )
        assert source.index("if (!imu_startup_calibration_enabled_)") < calibrate
        assert calibrate < accumulate < subtract < invert


def test_public_files_do_not_contain_developer_home_paths():
    roots = [
        PACKAGE_ROOT / ".github",
        PACKAGE_ROOT / "config",
        PACKAGE_ROOT / "docs",
        PACKAGE_ROOT / "include",
        PACKAGE_ROOT / "launch",
        PACKAGE_ROOT / "scripts",
        PACKAGE_ROOT / "src",
    ]
    files = [PACKAGE_ROOT / "CMakeLists.txt", PACKAGE_ROOT / "README.md"]
    for root in roots:
        files.extend(path for path in root.rglob("*") if path.is_file())

    for path in files:
        if "__pycache__" in path.parts or path.suffix == ".pyc":
            continue
        assert "/home/caio" not in path.read_text(
            encoding="utf-8", errors="ignore"
        ), path


def test_package_build_has_no_simulator_or_visualizer_dependencies():
    build_surface = "\n".join(
        (PACKAGE_ROOT / path).read_text(encoding="utf-8")
        for path in ["CMakeLists.txt", "package.xml", "launch/basalt_node.launch.py"]
    ).lower()

    for non_core_dependency in ["gazebo", "ros_gz", "px4", "rviz", "qt5"]:
        assert non_core_dependency not in build_surface


def test_dependency_setup_uses_bounded_core_build():
    setup = (PACKAGE_ROOT / "scripts" / "setup_basalt.sh").read_text(
        encoding="utf-8"
    )

    assert 'BUILD_JOBS="${BASALT_BUILD_JOBS:-2}"' in setup
    assert "BASALT_BUILD_ROS2_WRAPPER_CORE_ONLY=ON" in setup
    for excluded_dependency in ["pangolin", "realsense2", "rosbag", "gtest"]:
        assert f'"{excluded_dependency}",' not in setup
