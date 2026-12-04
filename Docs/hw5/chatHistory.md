# HW5 chat history

Calibration, controller tuning, deployments, and driving trials from December 3, 2026. The transcript preserves the conversation and progress updates in order. Times are Pacific, and workspace file links are relative to this document.

The final trial completed all eight lanes. [Trajectory](runs/20261203T223941/trajectory.png) | [Run summary](runs/20261203T223941/trajectory.json) | [Drive log](runs/20261203T223941/drive/hw5_coverage_20261203T223941.667464-0800.jsonl)

## Transcript

### User | 20:21:45

previously there was a script to calibrate distance and rotation. I need to recalibrate it, can you give a step by step on how to set it up for claibration?

### Codex progress | 20:21:46

I’ll look for the calibration script and check its arguments, measurement steps, and output so the instructions match this repo.

### Codex | 20:22:45

The original calibration scripts are still in the repo: `scripts/drive.py` for straight-line distance and `scripts/turn.py` for left and right pivots. If you’re recalibrating **HW3 SLAM, HW4 navigation, or HW5 coverage**, use the ROS procedure below. It measures the short bursts of motion those controllers use. [Original calibration script guide](../setup/robot_setup.md#L40)

### Recalibrate distance and rotation through ROS

1. **Set up the floor.** Use the same surface and a similar battery charge as your planned run. Tape a starting point for the robot’s center, a straight heading line, and a 90° reference. Have a tape measure and a protractor handy. Leave clear space for the full drive and for the robot to pivot.

2. **SSH into the RubikPi and start just the motor bridge.** Stop any running SLAM, navigation, coverage, teleop, or calibration process first. Use the ROS distro installed on the board. The example assumes Humble. `ls /opt/ros` will show what’s installed.

   ```bash
   ssh ubuntu@192.168.1.61
   source /opt/ros/humble/setup.bash
   cd ~/ros2_ws
   colcon build --symlink-install --packages-select robot_control
   source install/setup.bash
   ros2 run robot_control motor_control
   ```

   Leave this terminal open. Look for `Serial connection established on /dev/ttyUSB0` before proceeding. The samplers need neither the camera nor AprilTags. [Motor bridge source](../../robot_control/robot_control/motor_control.py#L92)

3. **Measure straight-line travel in a second SSH terminal.**

   ```bash
   source /opt/ros/humble/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 run robot_control translation_noise 3
   ```

   `3` is the nominal distance per trial in feet. Use a smaller number if you have limited floor space. Reset the robot to the same start and heading before each trial, then press Enter. Once it stops, measure how far the center moved **along the taped heading line** and enter decimal feet. For example, 2 ft 6 in is `2.5`. Record sideways drift separately. The sampler defaults to 10 trials. Enter `q` at a prompt to finish early. [Translation sampler guide](../hw3/noise-sampling/TRANSLATION_NOISE_SAMPLER.md)

4. **Measure left and right pivots separately.** Run these one at a time.

   ```bash
   ros2 run robot_control rotation_noise left --angle 90 --trials 5
   ros2 run robot_control rotation_noise right --angle 90 --trials 5
   ```

   Reset to the same center and heading before every turn. After the robot settles, enter the **actual turn angle as a positive number** for either direction. For example, enter `84` if it turned 84°. [Rotation sampler guide](../hw3/noise-sampling/ROTATION_NOISE_SAMPLER.md)

5. **Calculate and save the new rates.** Each sampler prints the log path. The final JSONL summary gives `commanded_moving_s` per trial, which excludes the stopped pauses. Average your measurements separately for forward, left, and right.

   | Setting | Calculation |
   |---|---|
   | `forward_speed_mps` | Mean measured feet × `0.3048` ÷ forward `commanded_moving_s` |
   | `left_rate_rps` | Mean measured left degrees × `π / 180` ÷ left `commanded_moving_s` |
   | `right_rate_rps` | Mean measured right degrees × `π / 180` ÷ right `commanded_moving_s` |

   Both turn rates go into YAML as positive magnitudes. The samplers read the installed `hw3_slam.yaml` and leave it untouched. Their results apply to the wheel commands and pulse timing they tested. Put the rates into the config for the controller you’re using and repeat a few trials to check the result. For HW3, rebuild and source the workspace before rerunning the samplers. For HW4 or HW5, you can pass your updated YAML with `controller:=/path/to/config.yaml`. [HW3 settings](../../robot_control/config/hw3_slam.yaml#L9) · [HW4 settings](../../robot_control/config/hw4_navigation.yaml#L1) · [HW5 settings](../../robot_control/config/hw5_navigation.yaml#L1)

### If you meant the original timed scripts

Stop `motor_control` first so the scripts have exclusive access to `/dev/ttyUSB0`. From the repo checkout on the robot, run one test at a time. These examples use the current wheel-command pairs.

```bash
python3 scripts/drive.py 0.25 0.20 1.0
python3 scripts/turn.py left 0.5 --left-speed 0.45 --right-speed 0.30 -t 5
python3 scripts/turn.py right 0.5 --left-speed 0.45 --right-speed 0.30 -t 5
```

The drive starts immediately. Repeat it from the same mark and divide mean distance in meters by the commanded duration. The turn script prompts before each trial and prints degrees per second when you enter the measured angle. Use those results for continuous timed motion and use the ROS procedure for short-pulse navigation. [Drive script](../../scripts/drive.py) · [Turn script](../../scripts/turn.py)

### User | 20:24:43

for drive what is the expected distance again?

### Codex | 20:24:48

For `python3 scripts/drive.py 0.25 0.20 1.0`, the old continuous-drive calibration puts a 1-second run at roughly **12 inches (30 cm)**. Use that as a ballpark and measure how far the robot’s center actually travels.

If you meant `ros2 run robot_control translation_noise 3`, the target is **3 feet (36 inches)** per trial.

### User | 20:27:40

how does the left turn work? why is it in pulses?

### Codex | 20:27:46

A left turn drives the **left wheels backward** (`L = -0.45`) and the **right wheels forward** (`R = +0.30`). That makes the robot pivot counterclockwise as viewed from above.

- **`scripts/turn.py left 0.5`** runs one continuous half-second turn per trial, then stops. It refreshes the motor command about 20 times per second during the turn. With `-t 5`, you get five separate trials, each with a prompt before it starts.
- **`ros2 run robot_control rotation_noise left`** breaks each nominal 90° trial into short bursts of up to **0.15 seconds**, with about **0.60 seconds stopped** between bursts.

The navigation controller uses those pauses to let the robot settle, take AprilTag observations, and update its heading before deciding how much farther to turn. The calibration sampler repeats the same burst-and-pause timing with no camera input. For that sampler, measure the **total angle after the full sequence**.

### User | 20:36:42

new_params.txt in robot_control/config ocntains new measurements. can you update the values used in hw5 to use this new calibration?

### Codex progress | 20:36:44

I’ll read the measurements, check how HW5 loads its motion settings, and update the calibration it uses by default.

### Codex | 20:37:58

Updated the [HW5 launch config](../../robot_control/config/hw5_navigation.yaml) and its Python defaults using `new_params.txt`. Bumped `robot_control` to `0.1.49`.

| Motion | Left command | Right command | Calibrated rate |
|---|---:|---:|---:|
| Forward | `0.25` | `0.20` | `0.3048 m/s` |
| Left pivot | `-0.46` | `0.41` | `1.570796 rad/s` |
| Right pivot | `0.44` | `-0.39` | `1.570796 rad/s` |

All 39 HW4 and HW5 offline tests passed. The rates come from one-second continuous trials. Their accuracy with HW5’s 0.05–0.15 s pulses still needs a robot check.

### User | 20:42:09

area_specs has been updated. the original tag nubmers were incorrect in association with their april tag

### Codex progress | 20:42:10

I’ll compare the updated area specs with HW5’s landmark map and correct the AprilTag IDs used for localization.

### Codex | 20:43:01

Updated the [HW5 landmark map](../../robot_control/config/hw5_course.yaml#L7) to match `area_specs.txt`. Clockwise from the top-left tag on the top wall, the IDs are now **0, 2, 3, 4, 5, 7, 8, 9**.

| Tag ID | Position | Center (m) |
|---|---|---|
| 7 | Bottom wall, near the left corner | `(0.4572, 0.0000)` |
| 8 | Left wall, near the bottom corner | `(0.0000, 0.4572)` |
| 9 | Left wall, near the top corner | `(0.0000, 2.2860)` |

The [HW5 plan](plan.md#L7) shows the corrected layout and flags the older PNG as historical. All 39 offline HW4 and HW5 tests passed. The package version is `0.1.50`.

### User | 20:43:42

robot is in position can you run the hw5 algorithm on the robot? reset nodes if needed

### Codex progress | 20:43:45

I’ll check what’s running on the RubikPi and which HW5 files are deployed, then verify the course settings before starting motion.

### Codex progress | 20:44:37

The board is idle. I found the surveyed course used for the previous HW5 run. I’ll reuse its start pose and footprint, apply the corrected tag map and calibration, and check localization with the motors disabled.

### User | 20:45:50

commit and push these changes to the robot

### Codex progress | 20:45:56

I’ll commit the HW5 calibration and tag-map changes, then update the RubikPi checkout. I’ll keep the unrelated workspace edits out of the commit.

### Codex progress | 20:47:08

Commit `602dd67` is on the RubikPi’s `hw5` branch. I’ll rebuild `robot_control` and verify that the installed package has the corrected map and calibration.

### Codex | 20:47:37

Committed the HW5 calibration and AprilTag corrections as `602dd67` and deployed the commit directly to the RubikPi’s `hw5` branch.

Rebuilt `robot_control` and verified that the installed HW5 configs match the commit. The board is running package version `0.1.50`, and the robot is idle.

### User | 20:57:26

ssh into ubuntu@192.168.1.61 to connect now and run the hw5 algorithm

### Codex progress | 20:57:31

I’ll connect to `192.168.1.61`, prepare the surveyed course with the corrected tag map, and check localization before enabling the motors.

### Codex progress | 20:59:19

The camera pipeline started, but HW5 logged no AprilTag observations while the robot was stationary. HW5 can start from the surveyed pose, so I’ll launch it and monitor whether it picks up tags as it moves.

### User | 21:00:30

is it detecting the april tags?

### Codex progress | 21:00:35

So far, no. HW5 logged zero AprilTag observations during the stationary check and the first 29 drive pulses. I’ll check the detector’s `/detections` topic directly.

### Codex progress | 21:01:11

Yes. The live detector saw tags **8 and 9**, and HW5 used tag **8** to update its pose. The drive log also shows accepted updates from tags **2 and 5**. The robot has completed its first lane.

### Codex progress | 21:03:05

HW5 is still running and has completed 3 of 17 lanes. It has now used both corrected left-wall tags, **8 and 9**, for pose updates.

### Codex progress | 21:05:02

The robot has completed 5 of 17 lanes. AprilTag pose updates are still coming in on the sweep.

### User | 21:08:10

robot has stopped, can you save the logs and chart the trajectory to see what went wrong

### Codex progress | 21:08:13

I’ll copy the run logs into the workspace, plot HW5’s estimated trajectory against the planned sweep, and check the events leading up to the stop.

### Codex | 21:10:49

Saved the logs and charts. HW5 completed **8 of 17 lanes** and stopped on lane 9 after **7 min 44 sec**. The estimated stop position was **(2.08 m, 1.43 m)**. [Trajectory chart](runs/20261203T205957/trajectory.png)

AprilTags were still being detected, but the filter went **50.8 seconds without accepting a pose update** after its last correction from tag 9. During that gap it rejected 121 observations before settling, 103 for timestamp checks, and 3 tag 3 observations as outliers. Replaying the logged motion shows position uncertainty reached **0.602 m**, crossing the **0.600 m** stop limit. [Localization timeline](runs/20261203T205957/localization_fault.png)

[Drive log](runs/20261203T205957/drive/hw5_coverage_20261203T205957.558558-0800.jsonl) · [Console log](runs/20261203T205957/drive.console.log) · [Run summary](runs/20261203T205957/trajectory.json)

### User | 21:15:51

added more tags in the area_specs, can you update the code accortdingly/

### Codex progress | 21:15:53

I’ll compare the new tag locations in `area_specs.txt` with HW5’s landmark map and update the config and tests.

### Codex | 21:16:43

Added AprilTags **21–24** to the [HW5 landmark map](../../robot_control/config/hw5_course.yaml#L16). I interpreted the sketch as placing each new tag at its wall’s midpoint, 4.5 ft from either corner.

| Tag | Wall | Center `(x, y)` in meters |
|---|---|---|
| 21 | Top | `(1.3716, 2.7432)` |
| 22 | Right | `(2.7432, 1.3716)` |
| 23 | Bottom | `(1.3716, 0.0000)` |
| 24 | Left | `(0.0000, 1.3716)` |

All 39 offline HW4 and HW5 tests passed. The local package is now `0.1.51`. The next robot run needs a surveyed course file with the expanded map because the previous run used a separate course override.

### User | 21:17:25

can you update the starting_config.png with the ne wtags

### Codex progress | 21:17:32

I’ll use the imagegen skill to update `starting_configuration.png` with the four midpoint tags and the corrected IDs from the current course map.

### Codex | 21:18:58

Updated [starting_configuration.png](starting_configuration.png) with tags **21–24** at the wall midpoints and corrected the older corner labels. I used ImageGen to match the existing markers and inward arrows. The start-detail inset still shows the 0.50 m measurement example.

### User | 21:20:28

push the new changes up to origin then pull on the robot

### Codex progress | 21:20:33

I’ll commit the 12-tag map and updated starting diagram, push `hw5` to `origin`, then pull and rebuild on the RubikPi. The run logs and unrelated edits will stay local.

### Codex | 21:21:24

Pushed `fdb08c1` to `origin/hw5` and pulled it onto the RubikPi at `192.168.1.61`. Rebuilt `robot_control` and verified that installed version `0.1.51` contains all 12 AprilTags. All 39 offline HW4 and HW5 tests passed.

### User | 21:22:00

the robot pulses make the run quite slow. is there a reasonable way to increase the time bewteen pulses while still keeping accuracy?

### Codex progress | 21:22:07

I’ll check how HW5 times each movement burst and pause, and how those settings affect localization and wall clearance.

### Codex | 21:22:41

Yes. If you mean **more driving time before each stop**, I’d try **0.25 s forward pulses on long straight sections** and keep the current **0.15 s cap for turns, waypoint approaches, and moves near walls**. A longer stopped pause could give the camera more time, but it would make the run slower.

The last run spent only **88 of 464 seconds** commanding motion. HW5 currently stops for **0.35 s to settle** and **0.25 s to observe** after each pulse. I’d keep that observation window for the first test. In the last run, about **22%** of stops that got an accepted AprilTag update got their first one at least **0.50 s** after the pulse ended. Cutting the pause across the board could drop some of those corrections. [HW5 settings](../../robot_control/config/hw5_navigation.yaml) · [Run log](runs/20261203T205957/drive/hw5_coverage_20261203T205957.558558-0800.jsonl)

The current controller rejects a pulse cap above **0.15 s**, so this needs a small code change. I’d give straight driving its own pulse cap, keep the **50 ms command refresh** and **150 ms watchdog**, and retain the wall-clearance check that shortens pulses near a boundary. At the same wheel speed and pause length, **0.25 s instead of 0.15 s gives about 47% more average speed on uninterrupted straights**. To check accuracy, compare lateral drift and accepted tag updates over one marked lane at both settings before running the full sweep. [Pulse timing and clearance code](../../robot_control/robot_control/hw4/control.py#L323)

### User | 21:22:59

could you increase forward pulses to 0.5s? rotation pulses are fine as is

### Codex progress | 21:23:04

I’ll give HW5 forward motion a 0.50 s cap and keep rotation at 0.15 s. I’ll verify that the controller still refreshes commands every 0.05 s and shortens forward moves near waypoints and walls.

### Codex | 21:24:26

Updated [HW5](../../robot_control/config/hw5_navigation.yaml) to allow **0.50 s forward pulses**. Left and right pivots still cap at **0.15 s**. The controller refreshes commands every 0.05 s and can shorten forward pulses near waypoints or walls.

All 42 offline HW4 and HW5 tests passed. Version `0.1.52` is ready locally. The longer pulses still need a robot trial.

### User | 21:24:35

push local change up and pull on the robot

### Codex progress | 21:24:37

I’ll commit the forward-pulse change, push `hw5` to `origin`, then pull and rebuild on the RubikPi.

### Codex | 21:25:46

Pushed `ec06882` to `origin/hw5`, pulled it onto the RubikPi, and rebuilt `robot_control`. Verified that installed version `0.1.52` uses a **0.50 s forward pulse cap** and a **0.15 s rotation pulse cap**. All 42 offline tests passed.

### User | 21:26:30

for the zigzag motion, can you make sure that after the long stretch, it turns 90 degrees, travels a bit, and then turns another 90 and travels back?

### Codex progress | 21:26:37

I’ll check how HW5 handles row changes and make sure the controller finishes each long pass, lines up for the short sideways leg, then lines up for the return pass.

### Codex | 21:28:08

Updated HW5 so each lane change follows the planned sequence **turn 90°, drive about 12 cm to the next lane, turn another 90°, then drive back**. The controller aligns to the planned lane directions even if the estimated pose is slightly offset at the turn.

All 43 offline tests passed, including a lane-change test that starts with a position offset. Version `0.1.53` is ready locally. The turn accuracy still needs a robot trial.

### User | 21:28:25

push changes to the robot

### Codex progress | 21:28:34

I’ll commit the lane-change update, transfer it to the RubikPi, and rebuild `robot_control` there.

### Codex | 21:29:32

Deployed commit `cb16622` directly to the RubikPi and rebuilt `robot_control` as version `0.1.53`. The offline test for the turn–shift–turn sequence passed on the board. Physical turn accuracy still needs a driving trial.

### User | 21:30:44

robot is setup, run the trial

### Codex progress | 21:30:52

I’ll start the trial with version `0.1.53`, the 12-tag map, and the new lane-change sequence. I’ll monitor the first transition and the final outcome.

### Codex progress | 21:32:13

The first lane change is in the log. HW5 turned left, drove the short connector, then turned left again and started the return pass. All four new midpoint tags have contributed pose updates.

### Codex progress | 21:34:12

The robot has completed 5 of 17 lanes in about 2½ minutes. The controller is still accepting AprilTag pose updates.

### Codex progress | 21:35:15

HW5 stopped after 6 lanes when it detected a second `motor_commands` publisher. I’ll check whether that publisher is still visible and confirm the motor bridge shut down.

### Codex | 21:35:45

HW5 completed **6 of 17 lanes in 3 min 34 sec**. The first lane change matched the intended sequence. The robot’s pose estimate showed a **93° turn, an 11.2 cm shift, and a 92° turn** before the return pass.

The controller stopped on lane 7 after detecting a second `/motor_commands` publisher. The publisher was gone by the time I checked, and the motor bridge had shut down. The robot needs to be returned to the marked start before retrying.

The trial log is saved on the RubikPi under `~/ros2_ws/hw5_lane_turns_xmJ46z/drive/`.

### User | 21:36:41

someone else ran something, can you run the trial from the start again

### Codex progress | 21:36:55

I’ll check that the competing publisher is gone and verify the robot is back at the marked start before launching a fresh trial.

### Codex progress | 21:38:02

The stationary tag check puts the robot about 3.5 cm from the marked start, facing within 1.2° of the planned heading. No competing motor publisher was visible, so I’ll start the retry.

### Codex progress | 21:40:28

The retry has completed 3 of 17 lanes and is still accepting pose updates from all four midpoint tags.

### Codex progress | 21:42:25

The robot has completed 7 of 17 lanes and passed the point where the previous trial stopped. No competing-publisher fault has recurred.

### Codex progress | 21:44:21

Ten of 17 lanes are complete. The retry has also passed lane 9, where the earlier run stopped on localization uncertainty.

### Codex | 21:49:44

The retry completed **13 of 17 lanes in 7 min 22 sec**. The competing motor-publisher fault did not recur.

On lane 14, a tag 21 update shifted the robot’s estimated position **54 cm toward the north wall**. That put the estimated clearance at **19.6 cm**, below the **24.9 cm** limit, so HW5 stopped. The log shows a jump in the pose estimate. The robot’s physical clearance at the stop is unverified.

The motor bridge shut down. The run log is saved on the RubikPi under `~/ros2_ws/hw5_retry_turns_vn64rG/drive/`.

### User | 21:49:49

the tiral stopped, what happened?

### Codex | 21:49:53

HW5 finished **13 of 17 lanes** and stopped on lane 14 when an AprilTag 21 update shifted its estimated position **54 cm toward the north wall**. The controller then estimated **19.6 cm** from the robot’s center to the wall, below its **24.9 cm** minimum, and stopped the motors.

The log shows a sudden jump in the position estimate. It doesn’t establish how close the robot physically was to the wall or why that tag update was so large.

### User | 21:53:05

in those cases can you ignore the new position estimate if such a massive jump happens

### Codex progress | 21:53:15

I’ll add a check that rejects a single AprilTag update if it would move HW5’s position estimate too far. I’ll verify that a rejected update leaves both the pose and its uncertainty intact.

### Codex | 21:54:43

HW5 now rejects any single AprilTag update that would shift its estimated position by more than **30 cm**. It logs the rejected jump and keeps the prior pose and uncertainty. Smaller corrections still go through the existing filter, and the wall-clearance and uncertainty stops remain active.

All 57 offline tests passed, including a check that a large jump is rejected and the next small correction is accepted. Version `0.1.54` is ready locally.

### User | 22:02:49

looking at the recording the issue was that it messed up the turn, so physically it wasnt in line anymore

### Codex progress | 22:03:06

That changes the diagnosis. If the robot was physically out of line, the tag update may have been revealing real drift. I’ll check the turn commands and estimated headings around the stop before deciding what to change.

### Codex progress | 22:04:25

The log shows that HW5 estimated it was facing west after the second left turn and then drove four half-second bursts before the large tag correction arrived. I’ll revise the pending jump filter so a discrepancy that large keeps the robot stopped. The turn rate still needs a physical measurement using HW5’s short pulses.

### Codex | 22:05:04

The recording points to the turn as the problem. The log shows HW5 estimated it was facing west after the second left pivot and drove four half-second bursts before tag 21 corrected its heading by **38°**. The exact physical turn angle still needs a measurement.

I revised the pending update so a tag correction over **30 cm** keeps the robot stopped for inspection. All 58 offline tests passed.

The turn calibration came from a continuous one-second pivot. To correct the turn itself, measure a 90° pivot using HW5’s actual **0.15 s bursts and 0.60 s pauses**. [ROS turn-check script](../../scripts/ros_turn_check.py)

### User | 22:05:17

push changes up and pull on robot

### Codex progress | 22:05:20

I’ll commit the revised pose-jump handling, push `hw5` to `origin`, then pull and rebuild it on the RubikPi.

### Codex | 22:06:23

Pushed `66a4de2` to `origin/hw5`, pulled it onto the RubikPi, and rebuilt `robot_control` as version `0.1.54`.

Verified the installed **30 cm pose-correction stop threshold**. Both targeted tests passed on the robot. The physical turn calibration still needs measurement.

### User | 22:06:52

run the updated iteration. Make sure to tsave it under runs this time too

### Codex progress | 22:07:01

I’ll verify the robot is back at the start, run version `0.1.54`, and save the logs and trajectory plot under `Docs/hw5/runs`.

### Codex progress | 22:09:55

Version `0.1.54` is running. The stationary tag check agreed with the marked start to within 3 cm, and the robot has completed 2 of 17 lanes.

### Codex progress | 22:11:53

The robot is through 5 of 17 lanes. AprilTag updates are still coming in, and none has triggered the new 30 cm guard.

### Codex progress | 22:13:51

HW5 has completed 9 of 17 lanes. It’s past the halfway point with no pose-jump stops so far.

### User | 22:15:59

it failed at the end, can you analyze what happened? is there a tag mismatch

### Codex progress | 22:16:08

The updated run stopped after 12 of 17 lanes on the uncertainty limit. I’ll save the logs and compare the last tag readings with the course map to see whether they point to a tag mismatch.

### User | 22:18:02

it happened on the final turn. it looked like it assumed a 90 degree rotation when it was less, so when it started the straigh tmotion it was way off

### Codex | 22:18:30

The log supports what you saw. On the last right turn before lane 13, HW5 commanded **1.00 s of rotation in short bursts** and estimated a **90.1° turn**. It then started the straight pass with an estimated heading of **2.0°**, without an accepted AprilTag update to verify that heading. The log records the modeled turn angle. The physical angle is still unmeasured.

I found **no evidence of a tag mismatch** among the tags observed together. For example, tags 0 and 21 measured **0.903 m apart** versus **0.914 m** in the map. After the last accepted update, all 114 logged detections were rejected by timing checks. HW5 stopped after **28.8 seconds without a pose update**, when position uncertainty exceeded **0.60 m**.

Saved under `Docs/hw5/runs/20261203T220833`. [Trajectory](runs/20261203T220833/trajectory.png) · [Uncertainty chart](runs/20261203T220833/localization_fault.png) · [Drive log](runs/20261203T220833/drive/hw5_coverage_20261203T220833.693849-0800.jsonl)

### User | 22:19:20

so it properly saw tags 9 and 0 when it performewd that turn

### Codex progress | 22:19:23

I’ll check which tag IDs were logged during the final right turn and whether HW5 accepted any of them.

### Codex | 22:19:33

Yes, the detector reported both IDs during the final right turn before lane 13. HW5 logged **34 detections of tag 0** and **6 of tag 9**. Every one failed a timing check: either the timestamp was outside the allowed window or the robot hadn’t settled yet.

So the camera saw both tags, but neither corrected the heading before HW5 began driving straight.

### User | 22:19:48

so why did it undershoot that rotation?

### Codex | 22:19:54

HW5 assumed the robot turned **90° per second whenever the wheels were commanded to pivot**. That rate came from one continuous one-second turn. In the trial, it added up **six 0.15 s bursts and one 0.10 s burst** and counted them as 90°.

Each burst starts from rest. If the wheels take time to start turning, those seven starts can produce less rotation than one continuous command of the same total duration. That’s the likely explanation for the undershoot. The log has no independent yaw measurement to confirm the exact cause or angle.

The tag detections failed the timing checks, so HW5 used the predicted 90° turn and started driving straight while the robot was still angled off the lane.

### User | 22:21:10

if it failed can you have it continue to do more bursts? also modify it to do a 1 second turn, then perform bursts to adjust if needed, since it was calibrated off of the 1 second turn = 90 degrees with current values

### Codex progress | 22:21:17

I’ll make each lane-change turn start with the calibrated 1-second pivot, then use short bursts if a fresh heading estimate shows it still needs correction. I’ll keep the robot stopped while it waits for that update.

### User | 22:21:47

also the zig zags can widen. assume a robot width of 35cm to reflect that of a roomba

### Codex progress | 22:22:27

I’ll widen the sweep for a 35 cm footprint. I’ll use a 30 cm maximum lane spacing for 5 cm of nominal overlap and keep the existing front-to-back length.

### User | 22:22:56

push changes, pull onto the robot, and run the trial

### Codex progress | 22:23:10

I’ll test the new turn sequence before pushing, including a simulated undershoot and a missing heading update. Then I’ll pull the build onto the robot and run the widened course.

### Codex progress | 22:25:13

The robot is on `fb06342`. The starting-pose check passed, and the widened route has 8 lanes spaced about 26.5 cm apart. I’ll start the driving trial now.

### User | 22:27:31

why did it halt?

### Codex progress | 22:27:37

I’ll check the live log to see whether HW5 is waiting for a heading update or has stopped on a fault.

### Codex | 22:28:58

HW5 completed **4 of 8 lanes** and stopped before starting lane 5. It finished the one-second right pivot, then waited three seconds for an accepted heading update. Tags **21 and 22** were visible, but the filter rejected all 54 post-settle readings as outliers. The robot stayed stopped.

The two tags were seen together in **27 frames**. Using their mapped positions, those frames put the robot’s heading at about **32.5°**, while HW5 predicted **0.2°**. That supports a substantial under-turn. The controller never got an accepted heading estimate to tell it how much more to turn.

Version `0.1.55` was pushed and pulled as commit `fb06342`. The trial is saved under `Docs/hw5/runs/20261203T222535`. [Trajectory](runs/20261203T222535/trajectory.png) · [Drive log](runs/20261203T222535/drive/hw5_coverage_20261203T222535.648904-0800.jsonl)

### User | 22:30:24

how to fix this underturning issue? it performs fine for the first couple turns but fails there

### Codex progress | 22:30:35

I’ll compare the earlier turns with the one that failed to see whether the error is consistent enough for a calibration change or needs feedback after each turn.

### User | 22:30:56

could it be the outlier filtering is too strict?

### Codex | 22:31:16

Yes. **The turn undershot, and the outlier filter blocked the correction.** Earlier right turns were about **9–10° short** and HW5 corrected them with extra bursts. On the failed turn, the heading error was about **32°**. Tags 21 and 22 both saw it, but their outlier scores were **14.2 and 13.6**, above the **9.21** cutoff.

I’d keep the current filter for normal driving and add a recovery check while stopped after a turn. If **two mapped tags in the same frame agree on the heading** and their spacing matches the map, use that heading to command another short pivot. Then stop and verify again before driving forward.

That would address this failure without loosening the filter for every single-tag reading.

### User | 22:33:31

yes loosen the outlier filter as well, and update the robot

### Codex progress | 22:34:26

I’ll loosen HW5’s outlier cutoff and add the two-tag heading recovery. Then I’ll test it against an undershoot, rebuild on the robot, and verify the installed behavior.

### Codex progress | 22:36:18

Replaying the failed turn’s readings, the new cutoff accepted both tags and commanded a short right correction. With the old cutoff, the two-tag recovery also produced a right correction. I’ll deploy the tested update now.

### Codex | 22:38:20

Updated the RubikPi to HW5 `0.1.56` (`4741a14`). The AprilTag outlier cutoff is now **16.0**, up from **9.21**. After a lane-change pivot, HW5 can also recover its heading from two same-frame tags whose spacing matches the map and use that heading to command another short correction.

Replaying the failed turn’s readings produced a **0.15 s right correction**. All 60 offline tests passed, including both targeted tests on the robot. The update still needs a driving trial.

### User | 22:38:27

now perform the driving trial

### Codex progress | 22:38:31

I’ll verify the robot is at the marked start, then run version `0.1.56` on the eight-lane course and save the trial under `Docs/hw5/runs`.

### Codex progress | 22:41:04

The robot has completed 3 of 8 lanes. The filter is accepting AprilTag updates, and the two-tag fallback hasn’t been needed so far.

### Codex progress | 22:43:01

Seven of eight lanes are complete. The robot passed the turn where the previous trial stopped and is on the final lane change.

### User | 22:43:33

trial finished, save results

### Codex progress | 22:43:35

HW5 completed all eight lanes in 3 min 37 sec. I’ll save the drive log, stationary check, course settings, and trajectory plot together.

### Codex | 22:44:27

HW5 `0.1.56` completed **all 8 lanes in 3 min 37 sec**. Estimated floor coverage was **66.9%** using the assumed 35 cm footprint width. The relaxed filter accepted two readings above the old cutoff, and the run completed using normal tag updates.

Saved under `Docs/hw5/runs/20261203T223941`. [Trajectory plot](runs/20261203T223941/trajectory.png) · [Run summary](runs/20261203T223941/trajectory.json) · [Drive log](runs/20261203T223941/drive/hw5_coverage_20261203T223941.667464-0800.jsonl)

### User | 22:45:15

save this chatlog in the hw5 docs for future reference as an .md file
