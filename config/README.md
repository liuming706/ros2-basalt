# Configuration assets

This directory contains example Basalt calibration and estimator JSON files.
They are useful for simulation and smoke tests, but they are not universal
camera profiles.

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

`verify_sim_vio_calibration.py` is an optional Gazebo-oriented validation tool.
It is not required by the core ROS 2 wrapper.
