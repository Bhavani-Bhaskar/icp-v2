# Shared comparison protocol — metric definitions 1.1

Status: implemented by the shared evaluator. Unsupported metrics remain explicitly unavailable.
Apply this protocol unchanged to ICP, NDT and LIO-SLAM. Record revisions explicitly;
never compare runs made under different protocol versions as if they were identical.

## Fair inputs and evaluation

- Use the same recording, selected sensor streams, start/end interval, output rate,
  hardware, playback speed, and timestamp convention for all approaches.
- Select the output rate after inspecting the datasets, then freeze it for every
  approach on that dataset. Do not drive estimator publication from reference arrivals.
- Start fresh on each run. No stored learned calibration, GPS, reference odometry,
  or reference-derived dynamic TF may feed estimation, initialization or calibration.
- Document algorithm-specific settings and calibration initialization. Compare against
  a baseline with the same allowed inputs; record deskewing and calibration ablations.
- Use one shared evaluator. Keep reference odometry and GPS comparisons separate.
  GPS is a position reference, not a complete orientation or velocity reference.
- Evaluate at a uniform time grid. Interpolate reference position linearly and
  orientation with SLERP; never extrapolate. Fix maximum interpolation bracket widths
  and estimate age limits from data inspection before evaluating any approach.
- Align frames once at the first common valid pose for the primary odometry comparison.
  Use a rigid transform with unit scale, applied only inside the evaluator. Do not fit
  the full trajectory to remove drift. Report the initial timestamp and transform.
- Compare the same physical point (base frame or sensor origin), including known lever
  arms. For GPS, document datum, antenna offset, valid-fix rules and frame alignment;
  mark the comparison unavailable if these cannot be established independently.
- Publish primary metrics over timestamps valid for all three methods, with the shared
  timestamp count and duration. Also publish per-method full-coverage metrics and all
  missing-output statistics so failed intervals cannot silently improve the score.
- Report causal output separately from revised trajectories after loop closure or
  smoothing. Include revision delay; never rank retrospective output as live accuracy.

## Identical reported metrics

Position errors use e_xy = sqrt(dx^2 + dy^2) and e_xyz = sqrt(dx^2 + dy^2 + dz^2).
For each: RMSE = sqrt(mean(e^2)), mean, median, p95, maximum (metres), sample count,
matched duration and final common-timestamp error. XY RMSE is the primary position score.

Orientation: geodesic rotation error acos(clamp((trace(R_ref.T R_est)-1)/2)), plus
absolute wrapped yaw error; report RMSE, mean, p95 and maximum in degrees where a
valid orientation reference exists.

Relative pose error: use exact 1 s and 10 s intervals, interpolated only within
valid brackets. Compute E = inv(inv(T_ref(t)) T_ref(t+dt))
* (inv(T_est(t)) T_est(t+dt)); report translation norm RMSE (metres) and rotation
angle RMSE (degrees), with pair counts. Require continuous valid coverage in each pair.

Endpoint drift: final common-timestamp XY and XYZ errors in metres, reference path
length in metres, and 100 * endpoint error / reference path length (%). Mark the
percentage unavailable for negligible path length. Report covered duration too.

Velocity: linear velocity vector RMSE in m/s and angular velocity vector RMSE in rad/s
only when reference fields and their frames are validated. Transform both to the same
frame and point; do not silently use zero-filled or unknown reference velocity.

Availability: requested and achieved output Hz, valid output coverage (% of grid),
missing grid samples, longest missing interval (s), startup delay (s), input scans,
processed/dropped/rejected scans, resets and tracking failures. No output is not zero error.

Runtime: mean/p50/p95/max scan-processing time (ms), end-to-end latency (ms) on a
shared clock where measurable, wall runtime, real-time factor = dataset duration /
wall runtime, CPU utilization and peak resident memory (MiB). Record CPU/thread limits,
machine details and timing boundaries. Higher-rate IMU propagation is not an ICP update.

Uncertainty: report covariance availability, finite/symmetric/positive-semidefinite
checks and position consistency only when supported. Never invent covariance values
to fill the message. Unsupported metrics are N/A with a reason, never zero.

## Saved evidence per run

Save under results/<approach>/<dataset>/<unique_run_id>/ without overwriting prior runs:
trajectory.csv, errors.csv, metrics.json, run.log, effective configuration, software
revision or source hashes, input identifiers, calibration history, trajectories.png,
error_vs_time.png and report.md. Keep a comparison report under results/comparison/.
metrics.json records protocol_version, units, alignment, validity thresholds, coverage,
reference provenance and whether output is causal or retrospective.

Completed baseline_v1 and version 2 experiments produce these artifacts. Large replay arrays remain local; compact reports and source are versioned in Git.

## Version 2 comparison extension

The cross-version evaluator extends the common mask to all six version/method trajectories and uses the same first common alignment timestamp. Metric formulas and validity thresholds remain unchanged. Consequently, its recalculated v1 values may differ slightly from original three-method reports. Method-specific voxel resolutions are recorded as algorithm settings, not assumed identical. Version 2 release timing uses concurrent processes pinned to separate physical cores; version 1 timing was sequential. Report this execution difference and do not claim a controlled runtime improvement. Existing recordings are development benchmarks, not held-out generalization evidence.

## Final three-version extension

The final comparison extends the unchanged metrics to nine trajectories (three
methods x three versions), one exact shared valid mask and first alignment time.
Original reports are retained. Own coverage accompanies common-mask scores.
`scan_stamp_diagnostic.json` also compares poses at shared original scan timestamps
with one fixed initial alignment, excluding compute latency and extrapolation;
this diagnostic is not a causal output score. `queue_diagnostics.json` simulates
FIFO processing from recorded costs; it is not a live ROS experiment. Plot gaps
are explicitly broken rather than joining unavailable intervals.
