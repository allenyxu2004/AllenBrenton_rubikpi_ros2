# HW5 implementation plan

Build a ROS 2 coverage controller for the approved 9 ft × 9 ft course. The robot will drive alternating parallel lanes, use the surveyed AprilTags to correct its pose, and check every move against virtual boundaries. Pursue a lower bound of **at least 90% coverage of the full 81 ft² floor** for the optional 20% extra credit. The [assignment handout](rubric/hw5-2026.pdf) lists the deliverables and the December 6, 2026 deadline.

## Course and landmark layout

Top-down view of the [area specifications](area_specs.txt). Arrows show which way the faces point. The origin is at the lower-left corner, +x is right, and +y is up. Each tag center is 1.5 ft along its wall from the nearest corner.

The [scaled starting configuration](starting_configuration.png) shows the provisional robot pose and offsets from the virtual walls.

```text
   +y
    ^
        (0,9)     0 v                        v 2     (9,9)
              +------------------------------------+
          8 > |                                    | < 3
              |                                    |
              |                                    |
              |                                    |
              |                                    |
          7 > |                                    | < 4
              +------------------------------------+  --> +x
        (0,0)     6 ^                        ^ 5     (9,0)
```

| Tag | Wall | Center (ft) | Center (m) | Faces |
|---|---|---:|---:|---|
| 0 | Top | (1.5, 9) | (0.4572, 2.7432) | Down (−y) |
| 2 | Top | (7.5, 9) | (2.2860, 2.7432) | Down (−y) |
| 3 | Right | (9, 7.5) | (2.7432, 2.2860) | Left (−x) |
| 4 | Right | (9, 1.5) | (2.7432, 0.4572) | Left (−x) |
| 5 | Bottom | (7.5, 0) | (2.2860, 0.0000) | Up (+y) |
| 6 | Bottom | (1.5, 0) | (0.4572, 0.0000) | Up (+y) |
| 7 | Left | (0, 1.5) | (0.0000, 0.4572) | Right (+x) |
| 8 | Left | (0, 7.5) | (0.0000, 2.2860) | Right (+x) |

The interior is clear. Encode the four surveyed perimeter lines as virtual walls in the course map and use the localized robot pose to enforce them. AprilTags provide pose observations. Before driving, survey the perimeter lines and planar tag centers, measure the black-square edge of the installed tags, and verify the camera extrinsics and usable viewing distances. If tag faces sit inside the perimeter lines, enter the surveyed centers. Choose and mark a repeatable start position and heading inside the inset, with at least one mapped tag visible from the startup heading or a safe pivot. Record the start pose and any survey corrections in the HW5 course YAML.

## Architecture and behaviors

| Component | Implementation |
|---|---|
| Course and sweep | Put the HW5 survey, start pose, margins, and coverage parameters in HW5 YAML. Generate horizontal lanes that span the target rectangle and alternate east/west, with short vertical connectors. Include lanes at both y edges and distribute the remaining lanes evenly to stay within the configured maximum spacing. Validate the start connector, lanes, and turns using HW4 rectangle and clearance logic. |
| Localization | Reuse HW4’s `FixedMapLocalizer` and HW3’s underlying EKF motion and AprilTag measurement models. Start from the marked pose, predict from calibrated pulses, and use fresh mapped observations after settling. Reuse the range, incidence, freshness, and innovation checks. Track the age of usable tag data alongside pose covariance. |
| Coverage supervisor | Use one priority-ordered state machine. Stop on invalid pose, command timing or bridge faults, or a run limit. Handle poor localization or a blocked move before advancing the sweep. Follow one lane or connector at a time, advance on confirmed waypoint arrival, and stop after the final lane. |
| Motion and virtual boundaries | Reuse HW4’s pulse/settle/observe pattern and waypoint steering. Apply a localization-based guard before every translation and pivot, including startup and recovery. Check that the swept envelope stays inside all four virtual walls, accounting for the enclosing body radius, clearance margin, position and heading error allowances, pivot drift, and travel before the watchdog stops the robot. Set the lane inset so there is room for this envelope and waypoint tracking error. Request a shorter safe pulse or a checked inward maneuver when feasible. Stop if localization or available clearance cannot support either. |
| ROS adapter and evidence | Add an `hw5_coverage` executable, launch file, and config entries in `robot_control/setup.py`. Launch the camera and AprilTag detector with the surveyed tag size. Publish pose and the planned path for plotting. Default to `drive:=false` for preview; in drive mode publish `motor_commands` at 20 Hz through the existing serial bridge, with zero commands during stops and on shutdown. |

Reuse HW4’s geometry and localization interfaces where they fit. Its navigation core assumes a single goal and can request a replacement route to that goal. Keep HW5 lane progress in its own supervisor so a recovery cannot silently skip a lane. Use the existing version source in the startup message and JSONL config event.

### Control flow

```mermaid
flowchart TD
    A[Load survey and validate sweep] --> B[Anchor surveyed start and check tag observations]
    B --> C[Update pose after pulse and settle]
    C --> D{Fault, run limit, or all lanes done?}
    D -->|Yes| Z[Publish zero commands and record outcome]
    D -->|No| E{Localization usable?}
    E -->|No| F[Stop translation and allow only boundary-checked scan pivots]
    F -->|Usable pose recovered| C
    F -->|Scan unsafe or timed out| Z
    E -->|Yes| G[Select next sweep waypoint]
    G --> H{Next pulse clears the virtual boundaries?}
    H -->|Yes| I[Run one pulse and settle]
    I --> C
    H -->|No| J[Try shorter pulse or checked inward recovery]
    J -->|Safe| I
    J -->|No safe motion| Z
```

Restart the interrupted segment from a checked re-entry point after recovery. If a correction reveals a gap behind the robot, revisit it or record the run as incomplete. Use bounded scan pivots only if the robot’s estimated footprint and uncertainty leave sufficient clearance. Derive the observation-age and pose-uncertainty thresholds from stationary and moving trials; test that the robot can refresh its pose across the lanes before committing to the full sweep.

## Coverage measurement and extra credit

1. **Measure the robot footprint before tuning.** Record the robot’s top-down outline and the position of the localization reference point within it. Use that outline for the estimated swept area. For the coverage guarantee, let `r` be the radius of the largest disk centered on the localization reference point that fits inside the measured outline, allowing for measurement error. For a rectangular footprint with a centered reference point, `r` is half the smaller measured dimension before applying that allowance. For virtual wall checks, use a separate enclosing radius from the same reference point to account for the full robot body during turns.
2. **Bound tracking error.** Let `e` be an upper bound on the distance from every point on each completed nominal lane to the closest point on its executed path. Include lateral drift, endpoint shortfall, and the error of the reference used to check tracking. Compare against a calibrated overhead video or other independent measurements with enough spatial and temporal resolution to justify the bound. An EKF covariance threshold or the worst error seen in a few trials alone gives an operating criterion or an empirical result.
3. **Check the full-floor lower bound before the full run.** For `e < r`, the triangle inequality guarantees coverage of the radius-`(r−e)` swath around each completed nominal lane. Clip the union of those swaths to the surveyed floor and divide its area by the full floor area. An offline grid can give a conservative lower bound by counting only cells entirely on the floor whose center-to-nearest-lane distance plus half the cell diagonal is at most `r−e`. Require a lower bound of at least 0.90, equivalent to 72.9 ft² on the 9 ft square. As a spacing check, the entire inset rectangle is covered when the largest lane gap `s` satisfies `s/2 + e ≤ r`. The full-floor calculation also accounts for edge strips and corners.
4. **Tune within the virtual walls.** If the bound is below 90%, try tighter lane spacing, perimeter passes that clear the swept-envelope check, or slower pulses and more frequent tag corrections to reduce tracking error. Recompute the bound with measured parameters. If 90% remains unsupported, report the conditional bound, the assumptions it needs, and the measured result separately. Exclude unfinished lanes from the verified lower bound.
5. **Report estimated coverage separately.** Rasterize the union of the measured robot outline as it translates and rotates along the estimated path. Apply each pose’s position and heading to the outline and clip the result to the full floor. Log each pulse start and predicted end before any stationary pose correction, and break the trace at missing data or resets. Check that the result is stable at finer grid and pose sampling resolutions. Show the coverage overlay, including any uncovered perimeter area, and label the EKF-based result as estimated coverage.

## Implementation and validation order

| Step | Work | Acceptance evidence |
|---|---|---|
| 1. Survey and configure | Record measured walls, tag centers and size, start pose, the robot outline relative to its localization reference point, and margins. Derive the coverage and enclosing radii from the outline. Check detector output and camera scale while stationary. | All eight IDs match the diagram and surveyed wall assignments. Pose observations agree with surveyed checkpoints within the tolerance selected for driving. |
| 2. Generate and preview | Build the sweep and preview it over the map with `drive:=false`. Exercise small rectangles, invalid margins, and blocked connectors offline. Compute the full-floor coverage lower bound for candidate spacing and measured or provisional radii and errors. | Lanes span the target, all planned segments pass the clearance check, and the preview identifies which parameter ranges can reach 90%. |
| 3. Integrate and test control | Wire localization, pulse control, virtual wall checks, and JSONL logging. Inject tag dropout, bad poses, bad timing, and unsafe candidate pulses in offline tests. Drive a single lane and verify a turn and intervention near a marked virtual wall on the robot. | The guard rejects unsafe translations and pivots, localization recovery either resumes the current lane or stops, and failure or completion produces zero wheel commands. |
| 4. Run and measure | Run the full sweep from the marked start. Log time, pose and covariance, tag acceptances, waypoints, commands, recovery events, and stop reason. Capture a video and collect an independent tracking reference where feasible. | Plot planned and estimated driven trajectories with walls, tag IDs, and coverage overlay. Report estimated full-floor coverage, the supported lower bound, run time, completed lanes, and interventions. Label partial runs with their stop reason. |
| 5. Assemble submission | Write the architecture rationale and module descriptions, include the control-flow diagram and performance results, link the video, and include the source code with the report. | Cross-check the report against handout items 1–8. Include the coverage derivation, its assumptions, and the evidence for the reported lower bound. |

## Run the implementation

Preview the map and sweep on a laptop from the repository root. The example tracking error below is only for exploring the bound. Repeat at a finer resolution to assess the raster approximation.

```bash
PYTHONPATH=robot_control python -m robot_control.hw5.plot \
  --course robot_control/config/hw5_course.yaml \
  --tracking-error-bound-m 0.02 --output hw5_preview.png
```

On the RubikPi, build and source the workspace, then launch without motor commands to check `hw5/path`, `hw5/pose`, and tag observations. Copy `robot_control/config/hw5_course.yaml` to the surveyed configuration, fill in the marked start, measured outline, tag size, and motion allowances, then set `surveyed: true` for the driving trial. Use the stationary and single-lane trials above to tune a copy of `robot_control/config/hw5_navigation.yaml` and pass it with `controller:=<path>`. The budgeted coast distance and pivot drift should include the measured motion after a stop request.

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_control hw5_coverage.launch.py
ros2 launch robot_control hw5_coverage.launch.py course:=./hw5_surveyed.yaml drive:=true
```

The node writes a JSONL run under `~/.ros/hw5`. Analyze a copy of that log on the laptop, or run `ros2 run robot_control hw5_plot` in a sourced workspace with Matplotlib installed. Supply `--tracking-error-bound-m` only when evaluating a specified error assumption. The companion JSON labels that result as a conditional lower bound and states whether it reaches 90%. The log analysis counts only completed lanes in that bound and uses logged motion pulses for the estimated swept footprint.

```bash
PYTHONPATH=robot_control python -m robot_control.hw5.plot \
  --log hw5_run.jsonl --output hw5_run.png
```
