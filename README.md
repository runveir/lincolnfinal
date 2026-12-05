This handoff contains the source artifacts for learning-based social navigation
research based on human teleoperation demonstrations. The repository includes
three Gaussian Process (GP) policy exports, a ROS 2 trajectory logger, a
standalone trajectory evaluator, tests, model validation records, and the
social-navigation evaluation methodology.

The GP policies predict joystick or commanded linear/angular velocity from
LiDAR, pose, and current velocity inputs. The trajectory logger records a
completed experiment and the evaluator computes post-run metrics without
controlling the robot.

## Directory structure

```text
LINCOLN_RESEARCH_HANDOFF/
├── README.md
├── TECHNICAL_README.md
├── MANIFEST.md
├── social_navigation_evaluation_methodology.md
├── TIAGo_Simulation_Setup_Guide.pdf
├── models/
│   ├── 3step_gp_export/
│   ├── Basic_GP_Baseline/
│   └── segment-based/
└── trajectory_logger/
    ├── launch/
    ├── resource/
    ├── test/
    ├── trajectory_logger/
    ├── package.xml
    ├── setup.cfg
    └── setup.py
```

Model interfaces differ. See `TECHNICAL_README.md` before loading a model.

## Documented and unverified environment

The requested target platform is Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic
11, and TIAGo-Lite. This list is the documented deployment target, not proof
of a completed live-system validation. No ROS, Gazebo, build, or live
experiment was run while preparing this handoff.

The logger package declares:

- `ament_python`
- `gazebo_msgs`
- `geometry_msgs`
- `launch`
- `launch_ros`
- `nav_msgs`
- `rclpy`
- `std_msgs`
- `tf2_ros`
- Python/pytest test support

The package metadata does not declare exact OS, Ubuntu, Gazebo, or Python
versions. Install them only for the target ROS 2 environment and verify
compatibility. The model-specific pinned runtime dependencies are in the
3-step and segment-based `requirements.txt` files. The baseline directory
does not contain a dependency file or standalone inference module.

## ROS 2 package setup

Place `trajectory_logger` in a ROS 2 workspace `src` directory, then build it
with the workspace-standard tools:

```bash
cd <workspace>
colcon build --packages-select trajectory_logger
source install/setup.bash
```

These commands follow the package's `ament_python` metadata. A build was not
run during handoff preparation.

## Running the trajectory logger

The existing launch file starts:

```bash
ros2 launch trajectory_logger ground_truth_frames.launch.py
```

The launch file sets:

- `use_sim_time=true`
- `robot_model_name=tiago_lite`
- `robot_base_frame=base_footprint`
- `world_frame=world`
- `odom_frame=odom`
- `sync_tolerance_sec=0.05`

The logger subscribes to odometry, `/cmd_vel`, `/scan`,
`/gp_controller/inference_diagnostics`, `/experiment/complete`, and
`/metrics/finish`. It also optionally subscribes to a configured
`gazebo_msgs/ContactsState` topic. Gazebo state is queried through
`/gazebo/get_entity_state`, and the launch name is TIAGo-Lite-specific.

Do not begin a run until robot and human tracking, transform frames, contact
configuration, and experiment metadata have been checked by the operator.
Recording or evaluation must not be used to enable unattended robot motion.

## Completing a run

The logger creates `trajectory_<run_id>/` beneath `output_dir`. Publish
`Empty` to `/metrics/finish` or `String` to `/experiment/complete` to trigger
completion. The logger flushes and closes streams, then triggers the evaluator
once for a completed run. Manual shutdown also attempts finalization.

The run directory contains JSONL streams and metadata:

```text
trajectory_<run_id>/
├── metadata.json
├── trajectory.jsonl
├── scans.jsonl
├── humans.jsonl
├── groups.jsonl
├── target.jsonl
├── gp_predictions.jsonl
├── contacts.jsonl
├── commands.jsonl
└── transforms.jsonl
```

Generated evaluator outputs are:

- `metrics.json`
- `evaluation_warnings.json`
- `report.txt`

## Running the standalone evaluator

The evaluator entry point is defined in `setup.py`, and the implementation
provides this CLI:

```bash
ros2 run trajectory_logger trajectory_evaluator --run-dir <completed_run_directory>
```

The script can also be invoked directly:

```bash
python3 trajectory_logger/trajectory_evaluator.py \
  --run-dir <completed_run_directory>
```

The only evaluator CLI argument is `--run-dir`. The directory must exist.
Evaluator output is written back into that run directory.

The evaluator reads the JSONL files listed above. Missing or invalid inputs
are reported with warnings and unavailable metrics are returned as `null`,
`unavailable`, or a null status rather than fabricated zero values.

## Loading the GP models

### 3-step GP

From `models/3step_gp_export/3step_gp`:

```bash
python3 -m pip install -r requirements.txt
python3 -c "from inference import load_model; print(load_model())"
```

The package also provides `policy.predict(history)` for a history of exactly
four observation mappings. See that package's README.

### Segment-based GP

From `models/segment-based/gptask3codefinal_gp`:

```bash
python3 -m pip install -r requirements.txt
python3 -c "from inference import load_model; print(load_model())"
```

The package provides
`policy.predict(lidar_ranges, x, y, yaw, current_linear, current_angular)`.

### Basic GP baseline

No standalone `inference.py` or pinned `requirements.txt` is included. The
directory contains the trained objects and a manual loading example in its
README, but it is not a complete standalone inference package. Do not claim
it has been independently executed.

## Troubleshooting

- `--run-dir` does not exist: evaluator exits with an argument error.
- Missing `metadata.json`: the evaluator records missing data and may mark
  nearly all source-dependent metrics unavailable.
- Missing contact topic/data: collision metrics remain unavailable; do not
  infer physical collision from SII, SGI, RMI or LiDAR.
- Non-monotonic timestamps or long gaps: source intervals are rejected or
  omitted according to the implementation.
- GP uncertainty missing or misaligned: RB remains unavailable or
  not applicable rather than a numeric estimate.
- Bad world/odom transform: human, group and target data are rejected if
  transform validity or synchronization requirements fail.
- Baseline model loading: use the included files and source documentation,
  but do not assume a ready-made inference command exists.

## Safety and known limitations

- No live ROS, Gazebo, human-tracking, contact-sensing, GP-integration,
  collision-detection, or physical robot validation is claimed.
- The logger's Gazebo entity-state mechanism, `/cmd_vel` interface,
  `tiago_lite` model name, and `/scan` assumptions are TIAGo-Lite/Gazebo
  specific and require adaptation for another platform.
- SII/SGI/RMI violations are not physical-collision events.
- AQ and RB are project-proposed metrics.
- The SPARC implementation source is identified but is not pinned to an
  immutable upstream commit.
- This package does not issue safety guarantees.

## Original PAL Robotics TIAGo Compatibility and Porting Requirements

**Compatibility classes**

- **Reusable:** evaluator metric logic and JSONL input/output architecture,
  subject to supplying the required run streams.
- **Adaptation required:** ROS topics and frames, LiDAR feature extraction,
  Gazebo entity-state and contact handling, odometry, command velocity
  interface, robot footprint, and human/group/target tracking.
- **Unverified:** original PAL TIAGo LiDAR/TF/topic parity, base controller
  behavior, collision source, GP uncertainty logging, and physical safety.

Porting checklist:

1. Verify PAL TIAGo scan topic, message type, angle convention, range units,
   and sensor frame; remap/transform bins exactly to model training.
2. Verify odometry topic/frame names and body-frame velocity fields.
3. Verify TF frames for `world`, odometry, base, and laser; preserve the
   world-to-odom conversion rather than assuming frames are identical.
4. Map GP and logger command interfaces to the TIAGo base velocity topic and
   controller limits.
5. Replace Gazebo `GetEntityState` polling or model-name assumptions; on
   physical TIAGo use authoritative localization/perception sources.
6. Configure an authoritative human tracking source and fixed/stable IDs.
7. Configure group geometry, target geometry and an authoritative contact or
   collision source.
8. Verify robot footprint and configure human/obstacle radii separately.
9. Run only supervised, bounded simulation validation before any physical
   deployment; document all safety interlocks and emergency-stop behavior.

"TIAGo-Lite is the currently documented target platform. Original PAL
Robotics TIAGo adaptation is feasible in principle, but compatibility has not
yet been demonstrated and requires interface verification and testing."
# lincolnfinal
# lincolnfinal
