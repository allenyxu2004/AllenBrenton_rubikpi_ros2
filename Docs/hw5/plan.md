# HW5 implementation plan

Build a ROS 2 coverage controller for the approved 9 ft × 9 ft course. The robot will drive alternating parallel lanes, use the surveyed AprilTags to correct its pose, and check every move against virtual boundaries. Pursue a lower bound of **at least 90% coverage of the full 81 ft² floor** for the optional 20% extra credit. The [assignment handout](rubric/hw5-2026.pdf) lists the deliverables and the December 6, 2026 deadline.

## Course and landmark layout

Top-down view of the [area specifications](area_specs.txt). Arrows show which way the faces point. The origin is at the lower-left corner, +x is right, and +y is up. Tags near corners are 1.5 ft along their walls from the nearest corner. Tags 21–24 are mapped to the wall midpoints shown in the sketch, 4.5 ft from either corner.

The robot starts with its center 1.5 ft (0.4572 m) from both the left and bottom walls, facing right at 0°. The [starting configuration diagram](starting_configuration.png) shows the twelve-tag layout and illustrates how to measure the offsets using a 0.50 m example.

```text
   +y
    ^
        (0,9)     0 v          21 v          v 2     (9,9)
              +------------------------------------+
          9 > |                                    | < 3
              |                                    |
         24 > |                                    | < 22
              |                                    |
              |                                    |
          8 > |                                    | < 4
              +------------------------------------+  --> +x
        (0,0)     7 ^          23 ^          ^ 5     (9,0)
```

| Tag | Wall | Center (ft) | Center (m) | Faces |
|---|---|---:|---:|---|
| 0 | Top | (1.5, 9) | (0.4572, 2.7432) | Down (−y) |
| 21 | Top | (4.5, 9) | (1.3716, 2.7432) | Down (−y) |
| 2 | Top | (7.5, 9) | (2.2860, 2.7432) | Down (−y) |
| 3 | Right | (9, 7.5) | (2.7432, 2.2860) | Left (−x) |
| 22 | Right | (9, 4.5) | (2.7432, 1.3716) | Left (−x) |
| 4 | Right | (9, 1.5) | (2.7432, 0.4572) | Left (−x) |
| 5 | Bottom | (7.5, 0) | (2.2860, 0.0000) | Up (+y) |
| 23 | Bottom | (4.5, 0) | (1.3716, 0.0000) | Up (+y) |
| 7 | Bottom | (1.5, 0) | (0.4572, 0.0000) | Up (+y) |
| 8 | Left | (0, 1.5) | (0.0000, 0.4572) | Right (+x) |
| 24 | Left | (0, 4.5) | (0.0000, 1.3716) | Right (+x) |
| 9 | Left | (0, 7.5) | (0.0000, 2.2860) | Right (+x) |

The interior is clear. Encode the four surveyed perimeter lines as virtual walls in the course map and use the localized robot pose to enforce them. AprilTag observations correct the robot pose against the fixed surveyed landmark positions. Choose and mark a repeatable start pose inside the inset, facing along a clear straight pass. Record the physical start pose and measured tag centers in the course YAML. Verify the tag size, camera extrinsics, and usable viewing distances from that pose and along the first pass.

## Architecture and behaviors

| Component | Implementation |
|---|---|
| Course and sweep | Generate a sequence of zigzag waypoints inside the virtual walls. The first leg follows the surveyed heading from the start. For the current bottom-left start, successive lanes alternate east and west and advance north. Validate all path segments using HW4 geometry. |
| Localization | Use the same `FixedMapLocalizer` as HW4. The surveyed start anchors the robot pose and the landmark positions stay fixed. Predict from calibrated pulses and use mapped AprilTag observations for pose corrections after settling. |
| Motion and virtual boundaries | Feed the fixed waypoint sequence to HW4’s navigator. Use its wheel calibration, pulse timing, waypoint tolerance, covariance limits, and body clearance checks. Shorten forward pulses when needed and stop if a corrected connector or pulse crosses the allowed clearance. |
| ROS adapter and evidence | Launch the calibrated camera and AprilTag detector, and publish pose and the fixed path. Publish `motor_commands` at 20 Hz in drive mode, with zero commands on stops and shutdown. Log completed lanes and pulse poses for coverage analysis. |

HW5 supplies an ordered path directly to HW4’s navigator. The robot advances through the list one waypoint at a time and stops after the final waypoint. HW5 uses the surveyed start to move straight away and continues motion prediction between usable tag observations within HW4’s covariance and wall limits.

### Control flow

```mermaid
flowchart TD
    A[Load survey and validate sweep] --> B[Anchor surveyed pose and start the straight pass]
    B --> C[Update pose after pulse and settle]
    C --> D{Fault, run limit, or all waypoints reached?}
    D -->|Yes| Z[Publish zero commands and record outcome]
    D -->|No| G[Follow next waypoint in the fixed path]
    G --> H{Connector and motion fit virtual walls?}
    H -->|Yes| I[Run one pulse and settle]
    I --> C
    H -->|No safe pulse or connector| Z
```

## Coverage measurement and extra credit

1. **Measure the robot footprint before tuning.** Record the robot’s top-down outline and the position of the localization reference point within it. Use that outline for the estimated swept area. For the coverage guarantee, let `r` be the radius of the largest disk centered on the localization reference point that fits inside the measured outline, allowing for measurement error. For a rectangular footprint with a centered reference point, `r` is half the smaller measured dimension before applying that allowance. For virtual wall checks, use a separate enclosing radius from the same reference point to account for the full robot body during turns.
2. **Bound tracking error.** Let `e` be an upper bound on the distance from every point on each completed nominal lane to the closest point on its executed path. Include lateral drift, endpoint shortfall, and the error of the reference used to check tracking. Compare against a calibrated overhead video or other independent measurements with enough spatial and temporal resolution to justify the bound. An EKF covariance threshold or the worst error seen in a few trials alone gives an operating criterion or an empirical result.
3. **Check the full-floor lower bound before the full run.** For `e < r`, the triangle inequality guarantees coverage of the radius-`(r−e)` swath around each completed nominal lane. Clip the union of those swaths to the surveyed floor and divide its area by the full floor area. An offline grid can give a conservative lower bound by counting only cells entirely on the floor whose center-to-nearest-lane distance plus half the cell diagonal is at most `r−e`. Require a lower bound of at least 0.90, equivalent to 72.9 ft² on the 9 ft square. The calculation includes edge strips, corners, and the shortened first lane.
4. **Tune within the virtual walls.** If the bound is below 90%, try tighter lane spacing, perimeter passes that clear the swept-envelope check, or slower pulses and more frequent tag corrections to reduce tracking error. Recompute the bound with measured parameters. If 90% remains unsupported, report the conditional bound, the assumptions it needs, and the measured result separately. Exclude unfinished lanes from the verified lower bound.
5. **Report estimated coverage separately.** Rasterize the union of the measured robot outline as it translates and rotates along the estimated path. Apply each pose’s position and heading to the outline and clip the result to the full floor. Log each pulse start and predicted end before any stationary pose correction, and break the trace at missing data or resets. Check that the result is stable at finer grid and pose sampling resolutions. Show the coverage overlay, including any uncovered perimeter area, and label the EKF-based result as estimated coverage.

## Implementation and validation order

| Step | Work | Acceptance evidence |
|---|---|---|
| 1. Survey and configure | Record measured walls, tag centers and size, start pose, the robot outline relative to its localization reference point, and margins. Derive the coverage and enclosing radii from the outline. Check detector output and camera scale while stationary. | All twelve IDs match the diagram and surveyed wall assignments. Pose observations agree with surveyed checkpoints within the tolerance selected for driving. |
| 2. Generate and preview | Build the sweep and preview it over the map with `drive:=false`. Exercise small rectangles, invalid margins, and blocked connectors offline. Compute the full-floor coverage lower bound for candidate spacing and measured or provisional radii and errors. | Lanes span the target, all planned segments pass the clearance check, and the preview identifies which parameter ranges can reach 90%. |
| 3. Integrate and test control | Inject tag dropout, bad poses, bad timing, and unsafe candidate pulses in offline tests. Drive a single lane and verify a turn and intervention near a marked virtual wall on the robot. | The shared navigator follows waypoint order, rejects unsafe motions, and publishes zero wheel commands when stopped. |
| 4. Run and measure | Run the full sweep from the marked start. Log time, pose and covariance, tag observations, waypoints, commands, and stop reason. Capture a video and collect an independent tracking reference where feasible. | Plot planned and estimated driven trajectories with walls, tag IDs, and coverage overlay. Report estimated full-floor coverage, the supported lower bound, run time, and completed lanes. Label partial runs with their stop reason. |
| 5. Assemble submission | Write the architecture rationale and module descriptions, include the control-flow diagram and performance results, link the video, and include the source code with the report. | Cross-check the report against handout items 1–8. Include the coverage derivation, its assumptions, and the evidence for the reported lower bound. |

## Run the implementation

Preview the map and sweep on a laptop from the repository root. The example tracking error below is only for exploring the bound. Repeat at a finer resolution to assess the raster approximation.

```bash
PYTHONPATH=robot_control python -m robot_control.hw5.plot \
  --course robot_control/config/hw5_course.yaml \
  --tracking-error-bound-m 0.02 --output hw5_preview.png
```

On the RubikPi, build and source the workspace, then launch without motor commands to check `hw5/path`, `hw5/pose`, and tag observations. Copy `robot_control/config/hw5_course.yaml` to the surveyed configuration, fill in the marked start, measured outline, tag size, and wall margin, then set `surveyed: true` for the driving trial. Use `controller:=<path>` to supply a copy of `robot_control/config/hw5_navigation.yaml` with any measured calibration adjustments.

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
