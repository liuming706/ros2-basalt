# Configuration assets

This directory contains one example Basalt stereo calibration and estimator
configuration. They are smoke-test fixtures, not universal camera profiles.

For a new sensor rig, provide:

- camera intrinsics and resolution for each eye;
- the full IMU-to-camera transform for every camera;
- camera/IMU time offset and update rate;
- continuous-time IMU noise density and bias random walk; and
- a Basalt VIO configuration appropriate for the platform and compute budget.

Pass the files with `calib_path` and `config_path`. A stereo calibration requires
two synchronized image topics. Never reuse an example calibration on physical
hardware unless every intrinsic, transform, noise value, and timestamp convention
has been verified.

Basalt expresses `vio_init_ba_weight` and `vio_init_bg_weight` as inverse
variances (`weight = 1 / sigma^2`). Derive them from stationary sensor data;
they are estimator priors, not runtime health limits.

## Mei camera calibration

The pinned Basalt build includes the Mei omnidirectional camera model used by
VINS-Fusion's `CataCamera`. Select it with `"camera_type": "mei"`. Its nine
intrinsics are ordered as `fx`, `fy`, `cx`, `cy`, `xi`, `k1`, `k2`, `p1`, and
`p2`. VINS-Fusion names the first four projection values `gamma1`, `gamma2`,
`u0`, and `v0`; map them directly to `fx`, `fy`, `cx`, and `cy`.

Example camera entry:

```json
{
  "camera_type": "mei",
  "intrinsics": {
    "fx": 320.0,
    "fy": 320.0,
    "cx": 320.0,
    "cy": 240.0,
    "xi": 0.62,
    "k1": -0.08,
    "k2": 0.012,
    "p1": 0.0015,
    "p2": -0.002
  }
}
```

Convert a VINS-Fusion-style calibration file with:

```bash
python3 scripts/vslam_calibration_to_basalt.py \
  /path/to/vslam_calibration.yaml \
  /path/to/example_stereo_calib.json
```

The default exports `camera0` and `camera1`. Use `--camera-indices 2,3` for a
different stereo pair or `--all-cameras` to export every camera declared by
`stereoPairNum * 2 + monoNum` (matching the original `vslam_app` loader). Mei distortion
parameters are mapped as `k1`, `k2`, `p1`, `p2`; pinhole cameras with nonzero
distortion are exported as Basalt `pinhole-radtan8`.

For rosbag2 playback, the node streams selected messages instead of loading the
whole bag into memory. Header-time playback uses a bounded reorder window of
100 ms by default; change it with `bag_reorder_window_ns` when the bag has
larger timestamp disorder. Set `bag_preserve_record_order:=true` to disable
timestamp reordering and replay the storage order directly.

In offline `rosbag2` mode the wrapper disables Basalt's
`config.vio_enforce_realtime` frame-dropping behavior automatically. This is
important for pure stereo VO, where dropping queued frames can make the pose
trajectory unstable.

The source YAML does not contain Basalt bias random-walk standard deviations.
The converter therefore defaults them to `accel_bias_std=1e-4` and
`gyro_bias_std=1e-5`, both strictly positive as required by Basalt. Replace
these assumptions with values from an IMU calibration when available:

```bash
python3 scripts/vslam_calibration_to_basalt.py \
  --accel-bias-std 1e-4 \
  --gyro-bias-std 1e-5 \
  /path/to/vslam_calibration.yaml \
  /path/to/example_stereo_calib.json
```
