#!/usr/bin/env python3
r"""将 vslam_calibration.yaml 转换为 Basalt 使用的标定 JSON。

依赖：Python 3 和 PyYAML。缺少 PyYAML 时可运行 python3 -m pip install PyYAML。
以下命令均在 ros2-basalt 仓库根目录执行。第一个路径是输入 YAML，第二个
路径可以是输出文件或目录。指定已有目录或以 / 结尾的路径时，在该目录下
生成 vslam_stereo_calib.json。输出文件可用于 ROS 启动参数 calib_path，
同名文件已存在时会被覆盖。

示例 1：导出默认双目 camera0 和 camera1。
    python3 scripts/vslam_calibration_to_basalt.py \
        config/vslam_calibration.yaml config/vslam_stereo_calib.json

示例 2：按指定顺序导出 camera2 和 camera3（输入 YAML 须声明这两路相机）。
    python3 scripts/vslam_calibration_to_basalt.py --camera-indices 2,3 \
        config/vslam_calibration.yaml config/vslam_cam2_cam3_calib.json

示例 3：设置 IMU 采样率为 400 Hz，并指定偏置随机游走标准差的备用值。
    python3 scripts/vslam_calibration_to_basalt.py \
        --imu-rate 400.0 --accel-bias-std 2e-4 --gyro-bias-std 2e-5 \
        config/vslam_calibration.yaml config/vslam_stereo_imu_calib.json

示例 4：将标定文件写到 config/generated/vslam_stereo_calib.json，目录不存在时自动创建。
    python3 scripts/vslam_calibration_to_basalt.py \
        config/vslam_calibration.yaml config/generated/

参数说明：
    --camera-indices 0,1    按指定顺序导出相机，默认 0,1，至少需要两路。
    --all-cameras          导出 YAML 声明的所有相机（stereoPairNum * 2 + monoNum），
                           忽略 --camera-indices。
    --imu-rate 200.0        IMU 采样率，单位 Hz，默认 200.0。
    --cam-time-offset-ns 0  相机到 IMU 的时间偏移，单位 ns，默认 0。
    --noise-fields-are-std  将 accel_noise_var 和 angv_noise_var 直接视为标准差；
                           不加此参数时按方差处理并取平方根。
    --accel-bias-std 1e-4   加速度计偏置随机游走标准差的备用值，默认 1e-4。
    --gyro-bias-std 1e-5    陀螺仪偏置随机游走标准差的备用值，默认 1e-5。
    --help                 查看命令行帮助。

如果 YAML 已提供偏置随机游走标准差，则优先使用 YAML 中的值。
输出的 T_imu_cam 将相机坐标变换到 IMU 坐标，计算式为 inv(D_T_I) * D_T_C。
"""

import argparse
import json
import math
from pathlib import Path

try:
    import yaml
except ImportError as exc:  # pragma: no cover - exercised by the CLI
    raise SystemExit("PyYAML is required: python3 -m pip install PyYAML") from exc


def parse_args():
    parser = argparse.ArgumentParser(
        description="Convert vslam_calibration.yaml to Basalt calibration JSON."
    )
    parser.add_argument("input", type=Path, help="Input vslam_calibration.yaml")
    parser.add_argument(
        "output",
        help="Output JSON path or directory (writes vslam_stereo_calib.json); "
        "end a new directory path with /",
    )
    parser.add_argument(
        "--camera-indices",
        default="0,1",
        help="Comma-separated camera indices to export (default: 0,1)",
    )
    parser.add_argument(
        "--all-cameras",
        action="store_true",
        help="Export every camera instead of --camera-indices",
    )
    parser.add_argument(
        "--imu-rate",
        type=float,
        default=200.0,
        help="IMU update rate in Hz (default: 200)",
    )
    parser.add_argument(
        "--cam-time-offset-ns",
        type=int,
        default=0,
        help="Camera-to-IMU timestamp offset in ns (default: 0)",
    )
    parser.add_argument(
        "--noise-fields-are-std",
        action="store_true",
        help="Treat accel_noise_var and angv_noise_var as standard deviations",
    )
    parser.add_argument(
        "--accel-bias-std",
        type=float,
        default=1e-4,
        help="Accelerometer bias random-walk std (default: 1e-4)",
    )
    parser.add_argument(
        "--gyro-bias-std",
        type=float,
        default=1e-5,
        help="Gyroscope bias random-walk std (default: 1e-5)",
    )
    return parser.parse_args()


def require_mapping(value, name):
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be a mapping")
    return value


def require_matrix(value, rows, cols, name):
    if not isinstance(value, list) or len(value) != rows:
        raise ValueError(f"{name} must be a {rows}x{cols} matrix")
    matrix = []
    for row in value:
        if not isinstance(row, list) or len(row) != cols:
            raise ValueError(f"{name} must be a {rows}x{cols} matrix")
        matrix.append([float(item) for item in row])
    return matrix


def matrix_multiply(left, right):
    return [
        [sum(left[row][k] * right[k][col] for k in range(len(right)))
         for col in range(len(right[0]))]
        for row in range(len(left))
    ]


def invert_transform(transform, name):
    rotation = [row[:3] for row in transform[:3]]
    translation = [transform[row][3] for row in range(3)]
    determinant = (
        rotation[0][0] * (rotation[1][1] * rotation[2][2] - rotation[1][2] * rotation[2][1])
        - rotation[0][1] * (rotation[1][0] * rotation[2][2] - rotation[1][2] * rotation[2][0])
        + rotation[0][2] * (rotation[1][0] * rotation[2][1] - rotation[1][1] * rotation[2][0])
    )
    if abs(determinant) < 1e-10:
        raise ValueError(f"{name} has a singular rotation matrix")

    for row in range(3):
        for col in range(3):
            dot = sum(rotation[row][k] * rotation[col][k] for k in range(3))
            expected = 1.0 if row == col else 0.0
            if abs(dot - expected) > 1e-3:
                raise ValueError(f"{name} rotation matrix is not orthonormal")

    # The source rotations are rigid transforms. Use the transpose for the
    # inverse, which is both clearer and numerically safer than a general 3x3
    # inverse after validating that the matrix is close to orthonormal.
    inverse = [[rotation[col][row] for col in range(3)] for row in range(3)]
    inverse_translation = [
        -sum(inverse[row][col] * translation[col] for col in range(3))
        for row in range(3)
    ]
    result = [
        inverse[row] + [inverse_translation[row]] for row in range(3)
    ]
    result.append([0.0, 0.0, 0.0, 1.0])
    return result


def transform_imu_to_camera(device_t_imu, device_t_camera):
    return matrix_multiply(invert_transform(device_t_imu, "Imu.D_T_I"), device_t_camera)


def matrix_to_quaternion(matrix):
    """Return normalized Hamilton quaternion (qx, qy, qz, qw)."""
    m00, m01, m02 = matrix[0]
    m10, m11, m12 = matrix[1]
    m20, m21, m22 = matrix[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        scale = 2.0 * math.sqrt(trace + 1.0)
        qw = 0.25 * scale
        qx = (m21 - m12) / scale
        qy = (m02 - m20) / scale
        qz = (m10 - m01) / scale
    elif m00 > m11 and m00 > m22:
        scale = 2.0 * math.sqrt(max(0.0, 1.0 + m00 - m11 - m22))
        qx = 0.25 * scale
        qy = (m01 + m10) / scale
        qz = (m02 + m20) / scale
        qw = (m21 - m12) / scale
    elif m11 > m22:
        scale = 2.0 * math.sqrt(max(0.0, 1.0 + m11 - m00 - m22))
        qx = (m01 + m10) / scale
        qy = 0.25 * scale
        qz = (m12 + m21) / scale
        qw = (m02 - m20) / scale
    else:
        scale = 2.0 * math.sqrt(max(0.0, 1.0 + m22 - m00 - m11))
        qx = (m02 + m20) / scale
        qy = (m12 + m21) / scale
        qz = 0.25 * scale
        qw = (m10 - m01) / scale
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        raise ValueError("transform rotation does not produce a valid quaternion")
    return [qx / norm, qy / norm, qz / norm, qw / norm]


def transform_to_basalt(transform):
    quaternion = matrix_to_quaternion([row[:3] for row in transform[:3]])
    return {
        "px": transform[0][3],
        "py": transform[1][3],
        "pz": transform[2][3],
        "qx": quaternion[0],
        "qy": quaternion[1],
        "qz": quaternion[2],
        "qw": quaternion[3],
    }


def flatten_coefficients(value, name):
    if not isinstance(value, list):
        raise ValueError(f"{name} must be a list")
    flattened = []
    for item in value:
        if isinstance(item, list):
            if len(item) != 1:
                raise ValueError(f"{name} must contain scalar entries")
            flattened.append(float(item[0]))
        else:
            flattened.append(float(item))
    return flattened


def camera_to_basalt(camera, index):
    camera = require_mapping(camera, f"Camera.camera{index}")
    model = str(camera.get("model_type", "Pinhole")).lower()
    camera_k = require_matrix(camera.get("cameraK"), 3, 3, f"camera{index}.cameraK")
    fx, fy = camera_k[0][0], camera_k[1][1]
    cx, cy = camera_k[0][2], camera_k[1][2]
    distortion = flatten_coefficients(camera.get("dist_coeff", []), f"camera{index}.dist_coeff")

    if model == "mei":
        values = [fx, fy, cx, cy, float(camera.get("mirror_coeff", 0.0))]
        values.extend((distortion + [0.0] * 4)[:4])
        intrinsics = {
            "fx": values[0], "fy": values[1], "cx": values[2], "cy": values[3],
            "xi": values[4], "k1": values[5], "k2": values[6],
            "p1": values[7], "p2": values[8],
        }
        return {"camera_type": "mei", "intrinsics": intrinsics}

    nonzero_distortion = any(abs(value) > 1e-15 for value in distortion)
    if nonzero_distortion:
        values = (distortion + [0.0] * 8)[:8]
        intrinsics = {
            "fx": fx, "fy": fy, "cx": cx, "cy": cy,
            "k1": values[0], "k2": values[1], "p1": values[2], "p2": values[3],
            "k3": values[4], "k4": values[5], "k5": values[6], "k6": values[7],
            "rpmax": 1e10,
        }
        return {"camera_type": "pinhole-radtan8", "intrinsics": intrinsics}

    return {
        "camera_type": "pinhole",
        "intrinsics": {"fx": fx, "fy": fy, "cx": cx, "cy": cy},
    }


def vector3(value, name):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{name} must contain three values")
    return [float(item) for item in value]


def positive_std(value, name):
    values = vector3(value, name)
    if any(item <= 0.0 for item in values):
        raise ValueError(f"{name} must be strictly positive")
    return values


def make_output(source, indices, args):
    imu = require_mapping(source.get("Imu"), "Imu")
    camera_root = require_mapping(source.get("Camera"), "Camera")
    stereo_pair_num = int(camera_root.get("stereoPairNum", 0))
    mono_num = int(camera_root.get("monoNum", 0))
    declared_camera_count = stereo_pair_num * 2 + mono_num
    if declared_camera_count <= 0:
        raise ValueError("Camera.stereoPairNum and Camera.monoNum declare no cameras")
    if any(index < 0 or index >= declared_camera_count for index in indices):
        raise ValueError(
            "camera index is outside the cameras parsed by vslam_app "
            f"(expected 0..{declared_camera_count - 1})"
        )
    device_t_imu = require_matrix(imu.get("D_T_I"), 4, 4, "Imu.D_T_I")
    image_size = camera_root.get("img_size")
    if not isinstance(image_size, list) or len(image_size) != 2:
        raise ValueError("Camera.img_size must contain [width, height]")
    resolution = [int(image_size[0]), int(image_size[1])]

    cameras = []
    transforms = []
    for index in indices:
        camera = camera_root.get(f"camera{index}")
        if camera is None:
            raise ValueError(f"Camera.camera{index} is missing")
        camera_transform = require_matrix(
            require_mapping(camera, f"Camera.camera{index}").get("D_T_C"),
            4,
            4,
            f"Camera.camera{index}.D_T_C",
        )
        transforms.append(transform_to_basalt(transform_imu_to_camera(device_t_imu, camera_transform)))
        cameras.append(camera_to_basalt(camera, index))

    accel_bias = vector3(imu.get("accel_bias", [0.0, 0.0, 0.0]), "Imu.accel_bias")
    gyro_bias = vector3(imu.get("gyro_bias", [0.0, 0.0, 0.0]), "Imu.gyro_bias")
    accel_noise = vector3(imu.get("accel_noise_var", [0.016] * 3), "Imu.accel_noise_var")
    gyro_noise = vector3(imu.get("angv_noise_var", [0.000282] * 3), "Imu.angv_noise_var")
    if not args.noise_fields_are_std:
        accel_noise = [math.sqrt(max(0.0, value)) for value in accel_noise]
        gyro_noise = [math.sqrt(max(0.0, value)) for value in gyro_noise]
    accel_bias_std = positive_std(
        imu.get("accel_bias_std", [args.accel_bias_std] * 3),
        "Imu.accel_bias_std",
    )
    gyro_bias_std = positive_std(
        imu.get("gyro_bias_std", [args.gyro_bias_std] * 3),
        "Imu.gyro_bias_std",
    )

    return {
        "value0": {
            "T_imu_cam": transforms,
            "intrinsics": cameras,
            "resolution": [resolution for _ in indices],
            "vignette": [],
            "calib_accel_bias": accel_bias + [0.0] * 6,
            "calib_gyro_bias": gyro_bias + [0.0] * 9,
            "imu_update_rate": args.imu_rate,
            "accel_noise_std": accel_noise,
            "gyro_noise_std": gyro_noise,
            "accel_bias_std": accel_bias_std,
            "gyro_bias_std": gyro_bias_std,
            "cam_time_offset_ns": args.cam_time_offset_ns,
        }
    }


def main():
    args = parse_args()
    if args.imu_rate <= 0.0:
        raise SystemExit("--imu-rate must be positive")
    if args.accel_bias_std <= 0.0 or args.gyro_bias_std <= 0.0:
        raise SystemExit("--accel-bias-std and --gyro-bias-std must be positive")
    if args.all_cameras:
        indices = None
    else:
        try:
            indices = [int(item.strip()) for item in args.camera_indices.split(",")]
        except ValueError as exc:
            raise SystemExit("--camera-indices must be comma-separated integers") from exc
        if not indices or len(set(indices)) != len(indices):
            raise SystemExit("--camera-indices must contain unique camera indices")

    with args.input.open(encoding="utf-8") as stream:
        source = require_mapping(yaml.safe_load(stream), "YAML root")
    if indices is None:
        camera_root = require_mapping(source.get("Camera"), "Camera")
        stereo_pair_num = int(camera_root.get("stereoPairNum", 0))
        mono_num = int(camera_root.get("monoNum", 0))
        declared_camera_count = stereo_pair_num * 2 + mono_num
        if declared_camera_count <= 0:
            raise SystemExit(
                "Camera.stereoPairNum and Camera.monoNum declare no cameras"
            )
        # Match vslam_app's loader: it reads exactly stereoPairNum * 2 + monoNum
        # entries and ignores any extra cameraN keys in the YAML file.
        indices = list(range(declared_camera_count))
    if len(indices) < 2:
        raise SystemExit("at least two cameras are required for stereo calibration")

    result = make_output(source, indices, args)
    output = Path(args.output)
    if output.is_dir() or args.output.endswith("/"):
        output /= "vslam_stereo_calib.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8") as stream:
        json.dump(result, stream, indent=4)
        stream.write("\n")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise SystemExit(f"conversion failed: {exc}") from exc
