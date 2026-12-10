# Technical Reference

This document describes the actual artifacts and implementation found in this
handoff. It distinguishes implementation-supported behavior from methodology
requirements and from live validation evidence.

## A. System architecture

The research pipeline is:

1. Human teleoperation demonstrations provide training data.
2. GP policy exports predict the next linear and angular velocity commands.
3. The ROS 2 logger records robot odometry, commanded/actual motion, scans,
   human and group state, target geometry, GP diagnostics and contacts.
4. The standalone evaluator reads a completed run directory and writes
   `metrics.json`, `evaluation_warnings.json`, and `report.txt`.

The logger is under `trajectory_logger/trajectory_logger/`. The evaluator is
under the same package. This is source layout, not a package build result.

## B. GP model inventory

### Basic GP baseline

- **Files:** `gp_model.pkl`, `preprocessing.pkl`, `model_config.json`,
  `test_reference.npz`, `validation.json`, and a README.
- **Architecture:** two independent GPy regression models:
  a linear-velocity model and an angular-velocity model.
- **Kernel:** `Matérn32(ARD=False) + RBF(ARD=False)` according to
  `model_config.json`.
- **Input:** 41 features: 36 LiDAR bins, `x`, `y`, `yaw`,
  `curr_linear_x`, and `curr_angular_z`.
- **Output:** next linear and angular velocity.
- **Normalization:** training means/stds in `preprocessing.pkl`.
- **Dataset:** 942 total samples, 808 training and 134 test samples.
- **Validation:** test R²/MSE/MAE are recorded in `validation.json`.
- **Independent inference:** not present as a runnable source module.
  A manual loading example is present, but it incorrectly references a
  nonexistent `JSONs/gp_model/` path. No requirements file or test script is
  included.

### 3-step sparse GP

- **Files:** complete standalone package under `3step_gp_export/3step_gp/`.
- **Architecture:** two sparse GPy regression models with 100 inducing points
  for each model.
- **Kernel:** final ARD RBF kernels with angular/linear status documented in
  `model_config.json`.
- **Input:** 164 features: four observations, oldest to current, each with
  36 LiDAR bins plus `x`, `y`, `yaw`, current linear velocity and current
  angular velocity.
- **Output:** next linear and angular velocity plus marginal predictive
  variances.
- **Preprocessing:** exact mean-pooling LiDAR binning and invalid-value
  handling are implemented in `inference.py`.
- **Inference API:** `inference.load_model()`; `SparseGPPolicy.predict(history)`.
- **Dependencies:** pinned in `requirements.txt`, including GPy 1.13.2.
- **Validation:** test/export parity records exist in `validation.json`.
  Export loading itself was not executed for this handoff.

### Segment-based GP

- **Files:** complete standalone package under
  `segment-based/gptask3codefinal_gp/`.
- **Architecture:** two independent GPy `GPRegression` RBF models.
- **Kernel:** RBF with 41 input dimensions.
- **Input:** 41 features: 36 LiDAR bins, `x`, `y`, `yaw`, current linear
  velocity and current angular velocity.
- **Output:** next linear and angular velocity plus marginal predictive
  variance.
- **Preprocessing:** 36 mean bins from raw ranges; invalid and over-range
  values follow `inference.py`.
- **Inference API:** `inference.load_model()` and
  `GPPolicy.predict(lidar_ranges, x, y, yaw, current_linear, current_angular)`.
- **Dependencies:** pinned in `requirements.txt`, including GPy 1.15.0.
- **Validation:** segment-wise test metrics and export parity are in
  `validation.json`; runtime loading was not executed.

## C. Evaluation metrics

Units use metres, seconds, radians and radians/second unless a field
explicitly states otherwise.

### SII

For human `i`,

`d_i = sqrt((x_r-x_i)^2+(y_r-y_i)^2)` metres,
`sigma_p=d_c/2`, and
`SII=max_i exp(-d_i^2/(2*sigma_p^2))`.

Reference defaults are `d_c=0.90 m` and `d_p=0.50 m`, where `d_p` is
`robot_radius + human_radius` or the configured physical distance. The
psychological threshold is `exp(-2)≈0.1353`. The physical threshold is
`exp(-d_p^2/(2*sigma_p^2))`.

Exceeding either threshold is a violation statistic, not evidence of
physical contact.

### SGI

For group `k`:

`sigma_g=r_g/2`,
`SGI=max_k exp(-||p_r-p_g||^2/(2*sigma_g^2))`.

The boundary threshold is `exp(-2)`. Full-trajectory and pre-arrival values
are reported separately. Convex-hull geometry is not used for SGI.

### RMI

For human `i`:

`beta_i=wrap(atan2(y_i-y_r,x_i-x_r)-theta_r)`
`phi_i=wrap(atan2(y_r-y_i,x_r-x_i)-theta_i)`

`RMI=max_i[(2+v_r*cos(beta_i)+v_i*cos(phi_i))/d_i]`.

Actual odometry speed and human ground-truth motion are required. The
implemented threshold defaults to `2/d_c` when no explicit threshold exists.
Zero distance is reported with a warning and not divided blindly.

### AQ

AQ is **project-proposed**, not literature-established.

Target arrival requires both position and heading tolerances. Position and
heading scores are:

`s_pos=exp(-E_pos^2/(2*sigma_pos^2))`,
`s_ang=exp(-E_ang^2/(2*sigma_heading^2))`.

Proposed defaults are `sigma_pos=0.25 m` and
`sigma_heading=0.50 rad`. AQ crossing geometry uses an explicit O-space
polygon or, when available, the convex hull of member positions. The formula
is:

`AQ=s_pos*s_ang*(1-max_pre_arrival_SGI)*exp(-N_cross)`.

If arrival is not reached, the operational implementation reports AQ zero;
if prerequisites are unavailable, it reports AQ null with a failure reason.
The methodology explicitly identifies this failed-arrival convention as
project-specific.

### RB

RB is **project-proposed** and uses genuine GP predictive standard deviation:

`sigma_v=sqrt(var_v)`.

Variance must be converted to physical units by applying the exact output
normalization. The future label is 1 if maximum SII over `(t,t+horizon]`
exceeds `exp(-2)`, provided the full horizon is observed.

`RB_h=2*AUROC(sigma_v,e_h)-1`.

Configured horizons are `[0.5,1.0,2.0]` seconds unless metadata supplies a
valid list. RB is null if the labels contain one class, samples are
unavailable, or timestamps cannot be aligned. A proximity-only AUROC control
is also reported. For non-GP policies it should be `not_applicable`.

### SPARC

The evaluator reports translational and rotational SPARC. It uses source
sim-time intervals and source odometry signals. The implementation uses:

- default padding level 4
- default cutoff 10 Hz
- default amplitude threshold 0.05
- negative spectral arc-length convention

The exact upstream implementation and immutable commit are not pinned.
Irregular or short signals may produce null and warnings.

### Jerk and acceleration

Linear and angular acceleration are finite differences of actual odometry
velocity using timestamps. Intervals longer than `max_valid_gap_sec` are
omitted.

Jerk is the finite difference of acceleration using the same valid interval
rule. Units are:

- linear acceleration: m/s²
- angular acceleration: rad/s²
- linear jerk: m/s³
- angular jerk: rad/s³

The implementation reports mean absolute and peak absolute values.

### Motion and trajectory statistics

The evaluator reports path length in metres, simulation duration in seconds,
mean/peak signed or absolute velocity, abrupt stops, reversals, heading
changes and invalid sample counts. Path intervals longer than
`max_valid_gap_sec` are not bridged. Wall duration is separate and depends on
metadata timestamps.

### Collision metrics

Contact metrics require an authoritative contact source. The evaluator:

- accepts `recording_sources.contacts.available=true`
- requires valid contact rows
- identifies robot/human and robot/obstacle contacts
- de-duplicates contact pairs
- reports event count and, for repeated contact samples, duration

Collision data is not inferred from SII, SGI, RMI or laser distance.

### Stops and reversals

The exact thresholds are configuration-driven and test the source tree for
motion event helpers. Missing configuration uses implementation defaults.
Every count is one deduplicated event, not a sample count.

## D. Coordinate frames and synchronization

The documented target architecture is:

- world/Gazebo frame
- odometry frame
- robot base frame
- source pose and sensor frames

The logger's launch file uses `world`, `odom`, and `base_footprint`.
It computes the world-to-odom transform from world-base and odom-base poses,
with odometry position interpolation and quaternion SLERP. The transform is
published only after the state query and odometry are synchronized within the
configured tolerance, default 0.05 seconds.

Human poses are transformed to odometry. Group and target geometries are
also transformed and timestamped. Invalid frame mismatches, non-monotonic
timestamps and synchronization failures are rejected or warned.

The evaluator validates frame IDs against metadata and rejects invalid,
non-monotonic or unaligned samples. The implementation does not claim that
all transform sources are perfect.

## E. Data integrity

### Required run streams

A completed run can be evaluated from JSONL records for:

- robot trajectory
- LaserScan
- human poses
- group geometry
- target geometry
- GP predictions
- contacts
- commands
- transforms

### Missing data

Missing files, malformed JSONL, invalid values, frame mismatch and large gaps
produce warnings. Metrics requiring unavailable sources remain unavailable.
The evaluator does not replace missing measurements with zero.

### GP uncertainty

The logger records `predictive_variance_physical` and associated prediction,
odometry and scan timestamps. It separately marks uncertainty valid. The
evaluator accepts only finite, valid, non-negative linear variance and
rejects predictions outside alignment tolerances. Variance is in m²/s² for
linear velocity and rad²/s² for angular velocity; the evaluator and logger
do not infer a standard deviation without a square root.

### Completion

The logger flushes and closes streams on normal/manual completion and creates
an `evaluation.triggered` marker so duplicate evaluation is refused. The
automatic evaluator process is timeout-limited and writes completion status
back to metadata.

## F. Validation status

Existing synthetic unit-test source files cover SII, SGI, RMI, AQ, RB,
SPARC, trajectory statistics, timestamps, missing sources, collision
deduplication and completion behavior.

Verified by this handoff preparation:

- source files and inventories
- methodology presence
- model/checkpoint and key source SHA-256 hashes
- ZIP can be verified post-packaging

Not independently verified:

- pytest execution and pass/fail state
- ROS package build
- linter pass
- model checkpoint loading
- baseline inference usability
- live logger/evaluator run
- live Gazebo/Human/Contact integration
- full experiment
- real-robot experiment

The `.pytest_cache` nodeids and 3-step/segment validation reports are evidence
of prior test activity, but they are not a substitute for an execution log.

## G. Original PAL Robotics TIAGo Compatibility

### Classification

- **Reusable:** JSONL/evaluator architecture and metric equations.
- **Adaptation required:** LiDAR interface, odometry, TF, command topic,
  Gazebo state queries, contact source, model names and robot footprint.
- **Unverified:** PAL TIAGo frame/topic names, sensor range convention,
  base controller behavior, human tracking, physical collision sensing and
  safety behavior.

The logger currently assumes `/gazebo/get_entity_state`, the
`tiago_lite` Gazebo model name, `/scan`, `/odom`, `/cmd_vel`, and
`base_footprint`.

This mechanism cannot be assumed to work on a physical TIAGo.

Porting requires mapping all topics and frames, reproducing LiDAR binning
exactly, validating odometry units and command semantics, replacing
Gazebo-specific state/contact sources, configuring footprint and contact
information, and performing supervised validation.

"TIAGo-Lite is the currently documented target platform. Original PAL
Robotics TIAGo adaptation is feasible in principle, but compatibility has not
yet been demonstrated and requires interface verification and testing."
