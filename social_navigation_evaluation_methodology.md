# Social-Navigation Evaluation Indices: Methodology and Implementation Specification

**Purpose:** This is the methodology reference for the two-file
evaluation system: - `trajectory_logger.py` records raw observations
during each experiment. - `trajectory_evaluator.py` computes indices and
trajectory statistics after the experiment.

Copilot Agent must read this document before implementation. Treat it as
the project-specific specification. Do not silently replace, simplify,
reinterpret, or omit an index. Expose unresolved design choices as
configuration parameters and record them in `metadata.json`.

------------------------------------------------------------------------

## 1. Research context and status of the indices

The project studies learning-based social navigation from human
teleoperation demonstrations. Gaussian Process (GP) policies are
evaluated in a simulated human-populated environment, including the task
of approaching a conversational group while maintaining socially
appropriate distances and motion.

  -----------------------------------------------------------------------
  Index                   Meaning                 Status
  ----------------------- ----------------------- -----------------------
  Social Individual Index Individual              Literature-based;
  (SII)                   personal-space          attributed to Truong
                          intrusion               and Ngo (2017)

  Social Group Index      Intrusion into a        Literature-based;
  (SGI)                   group's interaction     attributed to Truong
                          space                   and Ngo (2017)

  Relative Motion Index   Risk associated with    Literature-based;
  (RMI)                   relative robot-human    attributed to Truong
                          motion                  and Ngo (2017)

  Approach Quality (AQ)   Whether the robot       Proposed/customized for
                          reaches an appropriate  this project
                          group-approach pose     
                          without cutting through 
                          the group               

  Risk Bellwether (RB)    Whether GP predictive   Proposed/customized for
                          uncertainty anticipates this project
                          future social-comfort   
                          violations              
  -----------------------------------------------------------------------

SII, SGI and RMI form the literature-based foundation. AQ and RB are
project-specific proposed indices. Do not attribute AQ or RB to the 2017
paper or claim novelty without a literature review.

The evaluator observes and scores a run. It must not control the robot,
issue velocity commands, or influence policy behaviour.

## 2. Two-file architecture

### 2.1 `trajectory_logger.py` --- raw data collection only

During each experiment, record the time-stamped observations needed to
calculate all metrics:

**Robot** - Simulation timestamp. - Planar position `(x_r, y_r)`,
heading `theta_r`, and coordinate frame. - Commanded linear/angular
velocity. - Actual odometry linear/angular velocity. - GP predictive
variance or standard deviation for linear and angular velocity. - Model
identity and output-normalization information needed to interpret GP
uncertainty.

**Humans** - Stable human ID. - Position `(x_i, y_i)`, heading
`theta_i`. - Linear speed and, where available, velocity components.

**Groups** - Stable group ID. - Interaction-space centre and radius. -
Member IDs. - Geometry/configuration source. - Target approach pose
`(x_g, y_g, theta_g)`.

**Environment and collisions** - Closest human distance. - Closest
non-human obstacle distance, with its source. - Gazebo contact/collision
state and entity names, if an authoritative contact source exists. - Raw
LiDAR or obstacle observations if required for obstacle-distance
calculations.

**Experiment** - Run ID, policy/model name, world, robot configuration,
random seed and relevant configuration parameters. - Start/end
information and simulation timestamps.

The logger must not calculate final SII, SGI, RMI, AQ, RB, SPARC or
trajectory-level statistics. It records raw observations; the evaluator
interprets them.

Use simulation time consistently. Preserve original timestamps and
identify the coordinate frame for every source. For asynchronous
sources, use a documented synchronization/nearest-timestamp policy with
a configurable maximum time difference. Do not combine incompatible
frames or widely separated timestamps.

Missing/invalid data must remain missing (`null`/NaN with an explicit
validity indicator or warning), never silently become zero. Preserve raw
data so metrics can be recalculated later.

### 2.2 `trajectory_evaluator.py` --- calculations only

Read a completed run directory and compute the metrics in this document.
It must be independently executable against an existing run directory
without launching Gazebo or ROS nodes.

Produce: - `metrics.json` --- machine-readable results. - `report.txt`
--- readable per-run summary. - `evaluation_warnings.json` --- missing
inputs, invalid intervals, assumptions and unavailable metrics.

Do not modify raw data. Given identical raw input and metadata, the
evaluator must produce deterministic results.

### 2.3 Suggested run directory

``` text
results/
  trajectory_<run_id>/
    trajectory.csv
    humans.csv
    groups.csv
    collisions.json
    metadata.json
    metrics.json
    report.txt
    evaluation_warnings.json
```

The exact raw-data layout may be adapted to the existing project. One
CSV with structured JSON columns or multiple related files is acceptable
if timestamps and entity IDs allow unambiguous reconstruction. Do not
force variable-length human/group lists into ambiguous columns.

On normal completion or manual stop, the logger must flush and close its
files. The experiment manager should trigger evaluation exactly once per
run. The evaluator must also be manually runnable against a prior run
directory.

## 3. Notation, frames and reference parameters

Robot: - `p_r(t) = (x_r(t), y_r(t))`: planar position. - `theta_r(t)`:
robot heading. - `v_r(t)`: robot translational speed for RMI. -
`v_cmd(t), omega_cmd(t)`: commanded linear/angular velocity. -
`v_odom(t), omega_odom(t)`: actual odometry linear/angular velocity.

Human `i`: - `p_i(t) = (x_i(t), y_i(t))`: planar position. -
`theta_i(t)`: human heading. - `v_i(t)`: human translational speed.

Distance: - `d_i(t) = ||p_r(t) - p_i(t)||`. - `r_r`: robot
body/effective footprint radius. - `r_h`: human body radius. -
`d_p = r_r + r_h`: physical-safety reference distance. - `d_c`:
psychological/personal-space distance.

Angles must be expressed in a common world frame. Define `wrap(a)` to
map angles to `[-pi, pi]`. Position, heading and velocity must refer to
compatible timestamps and frames.

Reference values in the project draft: - `r_r = 0.25 m` -
`r_h = 0.25 m` - `d_p = 0.50 m` - `d_c = 0.90 m` - `v_max = 1.0 m/s`

These are reference assumptions, not guaranteed TIAGo-Lite or
human-model dimensions. Inspect the actual robot footprint and human
model dimensions. Store all chosen values in `metadata.json`; do not
silently substitute reference values when actual parameters are
unavailable.

Report valid and excluded sample counts. Use actual time intervals for
duration and integration; do not assume uniform sampling unless
verified.



## 3A. Mandatory world-to-odom ground-truth handling

This section is a mandatory coordinate-frame requirement and takes precedence over any assumption that Gazebo `world` and robot `odom` are identical.

### Raw actor data

Record raw actor poses and twists from `/gazebo/model_states` where that is the verified source. For every actor, retain:
- Stable Gazebo model/entity name.
- Raw world-frame position and orientation.
- Raw world-frame linear and angular twist, where available.
- Message/source timestamp and the qualified association between that timestamp and simulation time.
- Source topic and source frame (`world`).
- Any timestamp uncertainty or synchronization limitation.

Do not assume array ordering in `/gazebo/model_states` is stable. Associate actors by model name.

### Required transform

Before transforming any human, group centre/geometry, or target pose, obtain a valid, time-appropriate `world` → `odom` TF transform for the corresponding simulation timestamp.

For every transformed entity, record:
- Original source values in `world`.
- Transformed values in `odom`.
- Source timestamp.
- TF transform timestamp.
- Transform source/frame identifiers.
- Synchronization tolerance used.
- Transform validity flag.
- Explicit invalidity reason if the transform is missing, stale, unavailable at the requested time, or otherwise invalid.

Transform orientations and velocity/twist quantities consistently where they are used. Verify the TF direction and the semantics of the source twist before transforming it; do not assume that relabelling a frame is sufficient.

### Fail-closed rule

Until a valid `world` → `odom` transform is being published and verified:
- Preserve the raw world-frame observations.
- Mark transformed odom-frame human/group/target values invalid.
- Do not feed world-frame values into calculations that expect odom-frame values.
- SII, SGI, RMI, AQ and group-crossing calculations must be unavailable for affected samples/runs if their required inputs cannot be placed in a common verified frame.
- Do not assume an identity transform.
- Do not silently relabel world coordinates as odom coordinates.
- Do not mix valid and invalid coordinate-frame samples in a metric without an explicitly documented and mathematically valid handling rule.

The evaluator must exclude invalid cross-frame samples and report which metrics became unavailable, why, and how many samples were affected.

### Group geometry and target configuration

The existing group-centre visualization constants are not an authoritative SGI group-centre/radius configuration. The demonstration target is not automatically the target for an experiment.

Require explicit configuration for:
- Group centre in the source `world` frame.
- Group interaction-space radius.
- Group identity and member IDs.
- Target approach pose in the source `world` frame.

Transform these configured values into `odom` using the same time-valid transform requirement. SGI requires an explicitly configured interaction-space radius; do not infer it from visualization constants or substitute a convex hull.

### Architecture prerequisite

The two main implementation files remain:
- `trajectory_logger/trajectory_logger.py`
- `trajectory_logger/trajectory_evaluator.py`

Before live evaluation can satisfy this frame requirement, the experiment launch must provide a corrected, timestamp-aware `world` → `odom` TF publisher or another independently validated TF source.

The logger consumes and validates that TF; it must not manufacture an identity transform or calculate a substitute transform without an explicitly approved and validated method.

The architecture assessment must identify:
1. The actual `/gazebo/model_states` source and its timestamp semantics.
2. Whether actor names are stable and how each human is identified.
3. The source and timestamp of the `world` → `odom` transform.
4. Whether the transform is available at the actor sample timestamps.
5. The synchronization tolerance and stale-transform policy.
6. The explicit source-world group geometry and target-pose configuration.
7. Which metrics remain unavailable until these prerequisites are satisfied.

No live movement experiment is required to assess these dependencies. Do not change robot motion settings or start a movement experiment to test them.

## 4. Social Individual Index (SII)

### 4.1 Meaning

SII measures intrusion into an individual's personal space. Higher SII
means the robot is closer to at least one human.

### 4.2 Formula

For each human:

`d_i(t) = ||p_r(t) - p_i(t)||`

Set:

`sigma_p = d_c / 2`

Then:

`SII(t) = max_i exp( -d_i(t)^2 / (2 * sigma_p^2) )`

The maximum is over valid humans at that timestep. If no valid human
measurement exists, SII is unavailable for that timestep, not zero.
Although the maximum is determined by the nearest human, preserve
per-human distances in raw data.

### 4.3 Thresholds

Psychological/personal-space threshold:

`T_c = exp(-2) ~= 0.1353`

At `d_i = d_c`, SII equals `T_c`.

Physical-safety-distance threshold:

`T_p = exp( -d_p^2 / (2 * sigma_p^2) )`

For `d_p = 0.5 m` and `d_c = 0.9 m`, `T_p ~= 0.54`.

Interpretation: - `SII > T_c`: personal-space threshold exceeded. -
`SII > T_p`: robot entered the defined physical-safety-distance region.

**Important:** exceeding `T_p` is not proof of actual physical contact.
Determine physical collisions from simulator contact information or a
validated contact sensor.

### 4.4 Required SII outputs

-   SII time series.
-   Mean, standard deviation and maximum.
-   Percentage of valid timesteps above `T_c`.
-   Percentage above `T_p`.
-   Distinct violation episode count for each threshold.
-   Total violation duration and mean episode duration.
-   Integrated violation severity for each threshold.

For index `X(t)` and threshold `T_X`:

`severity_X = integral max(0, X(t) - T_X) dt`

Use actual timestamp intervals and a documented numerical integration
method. Invalid intervals must not be treated as zero-valued
observations. A configurable short-gap tolerance may merge interruptions
due to brief missing samples; record it in metadata.

## 5. Social Group Index (SGI)

### 5.1 Meaning

SGI measures intrusion into a group's shared interaction space. It is
distinct from SII: SII considers individuals; SGI considers the group's
interaction space.

### 5.2 Formula

For group `k`, let: - `p_gk(t)`: interaction-space centre. - `r_gk(t)`:
interaction-space radius. - `sigma_gk(t) = r_gk(t) / 2`.

Then:

`SGI(t) = max_k exp( -||p_r(t) - p_gk(t)||^2 / (2 * sigma_gk(t)^2) )`

Reference group-boundary threshold:

`T_g = exp(-2) ~= 0.1353`

At the interaction-space boundary, the group-specific Gaussian equals
`T_g`.

### 5.3 Geometry

Use the actual F-formation/group interaction-space centre and radius
supplied by the simulator or experiment configuration. Record the
source.

Do not replace the circular interaction-space formulation with a convex
hull of group members. A convex hull may be used as a separate
diagnostic for AQ group-crossing detection, but it is not
interchangeable with SGI.

If group geometry is unavailable at a timestep, SGI is unavailable at
that timestep. Do not infer a centre from human positions unless that
inference is explicitly part of the experimental method and documented.

### 5.4 Full and pre-arrival SGI

Because the task is to approach a group, entering its interaction space
may be expected at the final interaction stage. Report:

1.  **Full-trajectory SGI:** entire run.
2.  **Pre-arrival SGI:** only before the first valid target-arrival
    time.

This distinguishes intrusion during approach from intended final
interaction. If the target is never reached, pre-arrival extends to the
end of the valid trajectory and `arrival_reached=false`.

Report time series, mean, standard deviation, maximum, percentage above
`T_g`, violation episodes/durations and integrated severity for both
intervals.

## 6. Relative Motion Index (RMI)

### 6.1 Meaning

RMI uses relative position and motion direction to assess risk from how
the robot and people are moving. Two situations at the same distance may
have different RMI if they are approaching or moving away from each
other.

### 6.2 Formula

For each human `i`:

`beta_i = wrap( atan2(y_i - y_r, x_i - x_r) - theta_r )`

`phi_i = wrap( atan2(y_r - y_i, x_r - x_i) - theta_i )`

Then:

`RMI(t) = max_i [ (2 + v_r*cos(beta_i) + v_i*cos(phi_i)) / d_i ]`

Use the exact equation and angle conventions specified in the cited
Truong and Ngo (2017) method. Do not replace RMI with time-to-collision,
closest-point-of-approach or another generic risk metric.

Use actual robot odometry speed and human ground-truth speed/heading. Do
not use commanded robot velocity as a substitute for executed motion.

### 6.3 Reference scale

With reference maximum speeds of 1.0 m/s for robot and human and
`d_p = 0.5 m`:

`RMI_max = (2 + 1 + 1) / 0.5 = 8`

Reference motion threshold:

`T_m = 2 / d_c`

For `d_c = 0.9 m`, `T_m ~= 2.22`.

These depend on the reference parameters. Store selected values; do not
treat them as universal constants.

### 6.4 Numerical handling and outputs

If `d_i` is zero or below a configurable numerical epsilon, do not
divide blindly. Preserve the zero-distance observation, record a
critical proximity condition, and apply a documented finite handling
rule (e.g. mark RMI unavailable/infinite with a warning). Do not clip
values to the reference maximum unless the original method requires it.

If no valid human data exists, RMI is unavailable.

Report RMI time series, mean, standard deviation, maximum, percentage
above `T_m`, violation episodes/durations and integrated severity.

## 7. Common violation statistics

For each of SII, SGI and RMI:

`violation_percentage = 100 * violating_valid_samples / valid_samples`

`integrated_severity = integral max(0, X(t) - T_X) dt`

Also report distinct episode count, total violation duration, mean
episode duration and longest episode duration.

Use timestamps for durations. Do not infer duration from sample count
divided by nominal frequency unless sampling is verified uniform. State
how short missing-data gaps are handled. Exclude invalid samples from
the denominator.

## 8. Proposed Approach Quality index (AQ)

### 8.1 Status and purpose

AQ is proposed for this project; it is not one of the three
literature-based HCSI indices. It evaluates whether the robot reaches
its intended approach pose with acceptable position/orientation accuracy
while avoiding the group's interaction space during approach.

### 8.2 Target and arrival

Target pose:

`g = (x_g, y_g, theta_g)`

Arrival is the first timestamp at which both conditions hold:

`position_error(t) <= arrival_position_tolerance`

`abs(wrap(theta_r(t) - theta_g)) <= arrival_heading_tolerance`

Both tolerances are configurable and stored in metadata.

Record `arrival_reached`, `arrival_time_s` (null if not reached),
first-arrival position/heading errors, final errors, and target
validity.

Do not define the end of the trial as arrival. If the robot never
reaches the target, `arrival_reached=false`.

### 8.3 Final errors and component scores

At the final valid robot pose:

`E_pos = ||p_r(T) - p_g||`

`E_ang = abs(wrap(theta_r(T) - theta_g))`

`s_pos = exp( -E_pos^2 / (2 * sigma_pos^2) )`

`s_ang = exp( -E_ang^2 / (2 * sigma_theta^2) )`

Starting design scales: - `sigma_pos = 0.25 m` - `sigma_theta = 0.5 rad`

These are proposed design parameters, not literature constants. Make
them configurable and justify them in the report.

### 8.4 Group-space crossing

Count distinct crossings of the group's O-space before arrival.

The initial project proposal uses the convex hull of group-member
positions as an O-space crossing region. This is a separate geometric
diagnostic from SGI's circular interaction-space formulation. Do not use
the convex hull to calculate SGI.

For consecutive valid robot path segments, test intersection with the
configured O-space. Count distinct entry/crossing events, not every
timestep spent inside. If an explicit O-space polygon or canonical
boundary is available in the experiment configuration, prefer it and
record its source.

If the necessary group geometry is unavailable, crossing count is
unavailable rather than zero.

Let `N_cross` be the distinct pre-arrival crossing count.

### 8.5 AQ formula

`s_grp = (1 - max_pre_arrival_SGI) * exp(-N_cross)`

`AQ = s_pos * s_ang * s_grp`

AQ lies in `[0,1]` for valid inputs. Higher is better. Always report AQ
and all three component scores separately.

### 8.6 Failed-arrival rule

The initial proposal did not fully define scoring when the target is
never reached. For implementation, use this explicit operational rule
unless the researcher changes it:

-   If `arrival_reached=false`, report overall `AQ=0`.
-   Still report `s_pos`, `s_ang`, `s_grp`, final errors and crossing
    count as diagnostics.
-   Record a failure reason: target missing, position tolerance not
    reached, heading tolerance not reached, or insufficient valid
    trajectory.

This prevents a run that merely ends near the goal from being scored as
a successful approach. This is a project-specific methodological
decision and must be documented.

If there are no valid pre-arrival SGI samples, `s_grp` and AQ are
unavailable unless a separately justified convention is configured. Do
not silently set maximum SGI to zero.

## 9. Proposed Risk Bellwether index (RB)

### 9.1 Status and purpose

RB is proposed for this project. It tests whether GP predictive
uncertainty is associated with a future personal-space violation. The
intended question is whether the model becomes uncertain before a
socially uncomfortable situation develops.

### 9.2 Predictive uncertainty

Let `sigma_v(t)` be predictive standard deviation of the GP
linear-velocity output.

If the model supplies predictive variance:

`sigma_v(t) = sqrt(var_v(t))`

If output normalization was used during training: - Convert variance to
physical units by multiplying by output standard deviation squared. -
Convert standard deviation by multiplying by the absolute output
standard deviation.

Use the exact preprocessing for each GP package. Do not assume the three
models use identical normalization.

Do not confuse predictive variance, predictive standard deviation,
observation-noise variance or training residual error. Use genuine model
predictive uncertainty, not uncertainty reconstructed from prediction
errors.

### 9.3 Future violation label

For future horizon `k`:

`e_k(t) = 1 if max SII(s) for s in (t, t+k] > T_c; otherwise 0`

The future interval is strictly after `t`; do not include the current
SII sample. Create a label only if the complete future horizon is
observed. Do not label a truncated end-of-trial horizon as a negative
event.

Initial configurable horizons: - `k = 0.5 s` - `k = 1.0 s` - `k = 2.0 s`

Store horizons in metadata.

### 9.4 RB formula and interpretation

For each horizon:

`RB_k = 2 * AUROC(sigma_v(t), e_k(t)) - 1`

Interpretation: - `+1`: perfect ranking of positive future-violation
samples above negative samples. - `0`: chance-level discrimination. -
`-1`: inverse discrimination.

Calculate per policy, pooling valid samples across trials only when
uncertainty and future-event labels are correctly aligned. Preserve
per-trial event counts.

If labels contain only one class, AUROC is undefined. Report `RB_k=null`
with a warning and positive/negative sample counts. Never fabricate a
value.

### 9.5 Proximity-only control

Calculate:

`AUROC_proximity = AUROC(-d_h_min(t), e_k(t))`

where `d_h_min` is closest-human distance. Larger `-d_h_min` means
closer proximity.

Report: - `RB_k`. - Proximity AUROC. - Difference between uncertainty
AUROC and proximity AUROC. - Positive and negative sample counts. -
Number of distinct future-violation episodes.

The proximity baseline is a control, not a replacement for RB. Do not
claim uncertainty adds value merely because RB is positive; compare
against this baseline.

RB applies only to policies that expose genuine predictive uncertainty.
For non-GP baselines, mark it not applicable. Never fill missing
uncertainty with zero.

## 10. SPARC smoothness

Use the SPARC (Spectral Arc Length) implementation from:

https://github.com/siva82kb/SPARC

Inspect the actual repository implementation and API before coding. Do
not approximate SPARC with jerk or call a different formula SPARC.

The commonly documented interface is:

`sparc(movement, fs, padlevel=4, fc=10.0, amp_th=0.05)`

Verify the selected repository version, argument meanings, preprocessing
and return convention directly.

Use actual odometry-derived translational speed as the primary movement
signal, not commanded velocity. If rotational smoothness is also
computed, report it separately.

SPARC requires a sampled signal and sampling frequency. For irregular
timestamps: - Preserve original timestamps in raw data. - Resample to a
documented uniform time grid before calling the implementation. -
Document interpolation and gap handling. - Do not interpolate across
long missing intervals without a configured maximum gap. - Record
sampling frequency, cutoff frequency, padding level and amplitude
threshold.

Preserve the implementation's sign convention. SPARC is commonly
non-positive, with values closer to zero indicating smoother movement;
verify this for the selected implementation and tests. Short or invalid
trajectories yield null with a warning.

## 11. Additional trajectory and motion metrics

### 11.1 Path length

For consecutive valid planar positions:

`path_length = sum_t ||p_r(t+1) - p_r(t)||`

Do not bridge long missing-pose intervals. Define a maximum valid gap
and report omitted intervals. Use planar displacement.

### 11.2 Duration

`duration = last_valid_simulation_time - first_valid_simulation_time`

Report wall-clock duration separately if needed. Do not mix wall-clock
and simulation time.

### 11.3 Velocity

Use actual odometry: - Mean translational speed. - Peak translational
speed. - Mean absolute angular speed. - Peak absolute angular speed.

Clearly distinguish mean signed linear velocity from mean speed if both
are reported. Speed is non-negative.

### 11.4 Acceleration and jerk

Calculate linear and angular acceleration from actual odometry
velocities using actual timestamp differences.

Report mean absolute and peak absolute linear acceleration, and mean
absolute and peak absolute angular acceleration. Signed means, if
useful, must be labelled separately.

Jerk is separate from SPARC. Report RMS linear jerk, mean absolute
linear jerk and peak absolute linear jerk. Use documented numerical
differentiation/filtering; differentiation amplifies noise. If angular
jerk is calculated, label it separately and specify the signal
differentiated.

### 11.5 Abrupt stops

An abrupt stop is a transition from meaningful translational motion to
near-zero speed within a configurable time interval.

Configure: - Moving-speed threshold. - Stop-speed deadband. - Maximum
transition duration. - Minimum separation between counted events.

Count one event per transition, not every zero-speed sample.

### 11.6 Reversals

Count a reversal when actual signed linear velocity changes sign from
above the positive deadband to below the negative deadband, or vice
versa. Require the new sign to persist for a configurable
duration/sample count to suppress noise.

### 11.7 Heading changes

Unwrap yaw before differentiating or accumulating angular displacement.

Report total absolute heading change and the number of significant
heading-change events. Use a configurable threshold and event-separation
rule. Do not count each high-rate yaw sample as a separate event.

## 12. Physical collisions

Use authoritative Gazebo contact information or a validated contact
sensor.

-   Record contact entities and timestamps.
-   Merge consecutive contact samples from one continuous contact into
    one event.
-   Calculate duration only if start/end can be reliably identified.
-   Distinguish robot-human and robot-obstacle contact where entity
    names allow.
-   Do not infer collision from SII, SGI, RMI, LiDAR proximity or small
    distance alone.
-   If contact data is unavailable, report collision metrics as
    unavailable and explain why.

SII exceeding `T_p` is a physical-safety-distance violation, not an
actual collision.

## 13. Suggested metrics output

Use explicit units in field names. A possible structure:

``` json
{
  "run_id": "...",
  "policy_name": "...",
  "arrival_reached": false,
  "arrival_time_s": null,
  "path_length_m": null,
  "path_duration_s": null,
  "collision_count": null,
  "collision_duration_s": null,
  "sii": {
    "mean": null,
    "std": null,
    "max": null,
    "psychological_violation_percentage": null,
    "physical_distance_violation_percentage": null,
    "psychological_episode_count": null,
    "physical_distance_episode_count": null,
    "psychological_integrated_severity": null
  },
  "sgi": {
    "full_trajectory": {},
    "pre_arrival": {}
  },
  "rmi": {
    "mean": null,
    "std": null,
    "max": null,
    "violation_percentage": null,
    "episode_count": null,
    "integrated_severity": null
  },
  "aq": {
    "score": null,
    "position_score": null,
    "orientation_score": null,
    "group_score": null,
    "final_position_error_m": null,
    "final_heading_error_rad": null,
    "group_crossing_count": null,
    "failure_reason": null
  },
  "rb": {
    "0.5": {},
    "1.0": {},
    "2.0": {}
  },
  "sparc": {
    "translational": null,
    "rotational": null
  },
  "jerk": {},
  "motion": {
    "mean_linear_speed_mps": null,
    "peak_linear_speed_mps": null,
    "mean_abs_angular_speed_radps": null,
    "peak_abs_angular_speed_radps": null,
    "mean_abs_linear_acceleration_mps2": null,
    "peak_abs_linear_acceleration_mps2": null,
    "mean_abs_angular_acceleration_radps2": null,
    "peak_abs_angular_acceleration_radps2": null,
    "abrupt_stop_count": null,
    "reversal_count": null,
    "heading_change_count": null,
    "total_absolute_heading_change_rad": null
  },
  "data_quality": {
    "valid_sample_count": 0,
    "invalid_sample_count": 0,
    "warnings": []
  }
}
```

This is illustrative. The implementation may use a clearer nested
schema, but must preserve the meanings and units.

## 14. Metadata and reproducibility

Store: - Run ID, policy/model name and version. - World and robot
configuration. - Start/end simulation timestamps. - Human and group
configurations. - Target approach pose. - Coordinate frames and
timestamp synchronization policy. - Logger sampling frequency and actual
observed frequency. - Robot/human radii and safety distances. - SII, SGI
and RMI parameters/thresholds. - AQ tolerances, scales and
failed-arrival rule. - RB horizons and GP uncertainty
units/normalization. - SPARC implementation version and parameters. -
Jerk filtering/differentiation settings. - Stop/reversal/heading event
thresholds. - Collision source and entity-classification rules. -
Software versions and random seed where available.

A result without its parameter configuration is not fully reproducible.

## 15. Comparisons across policies and demonstrations

For policy comparisons, keep world, robot configuration, initial pose,
target, human/group layout and random seeds comparable. Use multiple
seeded trials and report mean and standard deviation across trials.

Metric direction: - Generally lower is better: SII, SGI, RMI, violation
percentages, collision count, jerk magnitude and abrupt-event counts. -
Higher is better: AQ and RB, with RB interpreted relative to the
proximity baseline. - SPARC: preserve the selected implementation's sign
convention; commonly, a value closer to zero indicates smoother motion.

Do not compare path length or duration without reporting target success.
A short failed trajectory is not necessarily efficient.

If standardizing relative to human demonstrations, define the
demonstration set and calculate:

`z_m = (m - mean_demo) / std_demo`

Store demonstration mean and standard deviation. If standard deviation
is zero or unavailable, standardized value is unavailable.

## 16. Required synthetic validation

Before live integration, create synthetic trajectories with analytically
known outcomes and test:

1.  SII at known distances, including `d_c` and `d_p`.
2.  SGI at group centre and boundary.
3.  RMI for stationary, approaching and receding configurations.
4.  RMI for different headings and relative directions.
5.  Violation percentages, durations, episode merging and integrated
    severity.
6.  AQ successful arrival.
7.  AQ failed arrival and failure penalty.
8.  Group-space crossing count without duplicate counts during
    continuous entry.
9.  RB with uncertainty preceding future SII violations.
10. RB when only one event class is present.
11. Proximity-only AUROC baseline.
12. Path length and duration.
13. Irregular timestamps and missing data.
14. Collision deduplication and entity classification.
15. SPARC API, preprocessing, sign convention and short-signal
    behaviour.
16. Jerk and acceleration with a known analytic velocity profile.
17. Abrupt stops, reversals and heading-change event counts.
18. Missing human, group, contact or GP uncertainty sources.
19. Manual and normal experiment completion.
20. Evaluation triggered exactly once.

Tests must not require robot movement. Do not enable autonomous motion
or launch extra Gazebo servers for unit testing.

## 17. Implementation constraints

-   Do not retrain or modify any trained GP model.
-   Do not change navigation policy or robot motion configuration.
-   Do not enable robot movement.
-   Do not launch multiple Gazebo servers.
-   Do not claim human tracking, group detection, contact sensing or
    uncertainty logging works until its source is located and tested.
-   Do not substitute commanded velocity for actual odometry.
-   Do not substitute proximity for physical contact.
-   Do not replace RMI with time-to-collision.
-   Do not use the convex hull for SGI; keep SGI's centre/radius
    formulation distinct from AQ crossing geometry.
-   Do not calculate RB for policies without genuine predictive
    uncertainty.
-   Do not describe AQ or RB as literature-established indices.
-   Do not silently change equations, thresholds, units or event
    definitions.
-   If a required source is missing, mark the metric unavailable with a
    warning instead of fabricating data.

## 18. References

Truong, X.-T. and Ngo, T. D. (2017). "Toward Socially Aware Robot
Navigation in Dynamic and Crowded Environments: A Proactive Social
Motion Model." *IEEE Transactions on Automation Science and
Engineering*, 14(4), 1743--1760.

SPARC reference implementation: https://github.com/siva82kb/SPARC

Verify the exact equations and parameter conventions against the cited
paper and the selected SPARC source version before finalizing. If the
source differs from this specification, report the discrepancy rather
than silently changing the method.

------------------------------------------------------------------------

# Copilot Agent: required first steps

Read this entire document before implementing the evaluation system.

The project must have exactly two main implementation files: 1.
`trajectory_logger.py` 2. `trajectory_evaluator.py`

Tests, configuration, documentation and output files are allowed, but do
not split metrics into separate implementation modules.

First inspect the existing workspace and report: - Proposed file
locations. - Existing ROS topics and simulator sources for each required
field. - Which metrics can be computed immediately. - Which metrics are
blocked by missing data sources. - Proposed logger-to-evaluator file
schema. - How experiment completion triggers evaluation exactly once.

Present the architecture assessment before changing code. After
approval, implement and validate using synthetic data only. Do not run a
live movement experiment.
