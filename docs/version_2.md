# Version 2 experiment

Version 1 is preserved in Git tag `v1` (commit message `version 1`) and remains selectable with `--version v1`. Version 2 is implemented in estimator_v2.py and registration_v2.py. No MCAP recording, cache content, reference trajectory, or sensor timestamp is rewritten.

## Changes by approach

- ICP: cached local-map registration in a stable keyframe coordinate frame; 0.3 m source/map voxelization; robust point-to-plane optimization with 1.2 m then 0.5 m correspondence gates. Eight recent keyframes provide persistent geometry.
- NDT: cached dense 0.15 m keyframe maps, independent Gaussian matching at 2, 1 and 0.5 m, ten iterations maximum per scale. No ICP refinement is hidden in this backend. Sparse unsupported Gaussian maps are rejected.
- LIO-SLAM: the same finer robust registration plus up to eight spatially nearest mapped keyframes and four recent keyframes. Reuse depends only on the estimated trajectory. Gyro rotation initializes matching; it no longer replaces part of the optimized LiDAR attitude afterward. This avoids creating a pose that was not jointly optimized against the map. It remains a loosely coupled gyro-aided prototype, without accelerometer/bias/lever-arm estimation.
- Shared: compose incremental gyro rotations on SO(3), use observed angular motion for between-scan output, insert keyframes after 0.15 rad rotation as well as translation/time triggers. Snapshot source hashes at run start and record actual method settings.

## Evaluation discipline

The first experiment (`candidate_v2`) uses dataset_1 to check the complete pipeline. It improved all three XY RMSE scores; no numerical parameter search was performed. Generic settings were then frozen for the final `improved_v2` replays on both datasets. Existing recordings are development benchmarks: they cannot establish performance on unseen data. GPS/odom are never read by estimation, including map reuse and calibration. Deskew remains disabled because scan timing semantics are unresolved.

Final replays run as three independent one-thread processes pinned to different physical CPU cores (2, 4 and 6), one method per process. The two datasets run sequentially within each process. Host memory bandwidth and background activity are shared. Accuracy comparisons use an exact common timestamp mask across all six version/method trajectories and one common initial alignment timestamp. Coverage and failure metrics remain visible. Runtime is measured, but v1 ran sequentially and v2 concurrently; speed comparisons are not controlled head-to-head measurements.

The published comparison reports all outcomes, including regressions in secondary metrics or processing cost. Retrospective loop optimization is not substituted for causal scores.

## Design references

- https://www.open3d.org/docs/latest/tutorial/t_pipelines/t_robust_kernel.html
- https://pointclouds.org/documentation/tutorials/normal_distributions_transform.html

These document robust point-to-plane residuals and voxel-Gaussian registration; our NDT is a custom nearest-Gaussian variant.
