# Experiments

All numbers are Gazebo measurements from 2026-12-16. Raw data:
[`results/2026-12-16`](../results/2026-12-16), every table:
[`summary.md`](../results/2026-12-16/summary.md). Nothing here was measured on a physical robot.

## Reproduce

    ros2 launch turtlebot3_color_follower simulation.launch.py gui:=false
    ros2 launch turtlebot3_color_follower color_follower.launch.py      # second terminal
    # third terminal
    ros2 run turtlebot3_color_follower experiment latency   --repeat 10 --out results/new/latency
    ros2 run turtlebot3_color_follower experiment tuning    --out results/new/tuning

**Now stop `color_follower.launch.py` in the second terminal and start it again.** Tuning leaves its last candidate
gains active. The restart loads the frozen gains from `config/params.yaml`: P 2.2; PD 2.2, 0.2, 0.1 s;
SMC λ 2.0, k 0.6, φ 0.37. To check:
`ros2 param get /visual_servo_node smc.lam`. Then:

    ros2 run turtlebot3_color_follower experiment alignment --out results/new/alignment
    ros2 run turtlebot3_color_follower experiment scenarios --out results/new/scenarios
    ros2 run turtlebot3_color_follower experiment scenarios \
      --only detector_silence --repeat 5 \
      --out results/new/detector_recovery
    python3 tools/evaluate_perception.py

Each trial stores the gains it ran with. All 30 recorded evaluation trials ran with the frozen gains.

Figures and tables from the recorded data, without a running simulation:
`python3 tools/analyze_results.py results/2026-12-16 docs/figures`. It needs `latency`, `alignment`, `scenarios`,
`detector_recovery` and `baseline/headless.csv.gz`. The commands above create all but the last, which comes from
`tools/record_baseline.py`. `tuning` and `exploratory` are kept as evidence and not read.

The runner refuses to start if anything else publishes `/cmd_vel`, and refuses to overwrite data.

**Data format.** `trials.jsonl` has one line per trial (settings, gains, metrics, outcome, failure
reason, real-time factor). `samples/<trial>.csv.gz` has one row per velocity command. `true_*` is
Gazebo ground truth, `odom_*` is the odometry that Gazebo's drive plugin publishes. Simulation and wall time
are both logged. Recorded files are never edited. Two fields in the `trials.jsonl` of 2026-12-16 are
superseded, see [corrected timing definitions](#corrected-timing-definitions).

## Controller comparison

30 trials: P, PD, SMC × 5 heading offsets (-0.40, -0.20, 0.15, 0.30, 0.45 rad) × 2 conditions.
The robot starts 2.5 m from the target and only rotates. Same poses, perception, supervisor, speed
limit and disturbance for all; only the angular law differs. The order of controllers rotates.

- **Nominal:** 12 s.
- **Disturbed:** +0.15 rad/s from 8 to 14 s after takeover. It is added *after* the controller's
  ±0.6 rad/s limit and *inside* the node that owns `/cmd_vel`. The controller is not told.

Fixed before the evaluation: gains (tuned at +0.25 rad, see
[control design](control_design.md#7-gains)), offsets, and the success criterion
`|e| ≤ 0.05` until the end of the phase, for at least 2 s.

**Outcome.** All 30 trials achieved initial alignment. During the disturbance, SMC returned to the
±0.05 band in 5/5 trials. P and PD kept a steady offset outside it and returned in 0/5. "All
trials succeeded" therefore means initial alignment, not disturbance rejection.

### How to read the metrics

- **Settling** needs the error to stay in the band for **2 s**. **Rejection** (return during the disturbance)
  and **recovery** (return after its removal) need only **1 s**, because the disturbance lasts just 6 s.
  Do not compare these times directly.
- **Remaining error** is the mean of `|e|` in the last second of the disturbance.
- **Peak error** (`dist_peak_error`) covers the time from the start of the disturbance to the *end of the trial*,
  so it includes the rebound after removal. It is a weak metric here: when the wheels break away from standstill, the
  simulated robot jerks at up to about 1 rad/s for some 50 ms, in a random direction. This appears in
  Gazebo's ground truth. `/odom` shows it too, but comes from the same simulator and is not independent
  confirmation. It affects all controllers.
- **Command variation** describes smoothness. It is not evidence about mechanical chattering.
- Five offsets are five different conditions, not five samples of one. The spread is mostly
  the effect of the offset, so compare controllers offset by offset. No significance is claimed.

### Findings

These hold for the tested gains, one distance, one disturbance size and rotation only.

1. **P settled fastest** without disturbance (median 0.63 s; PD 0.86 s, SMC 1.27 s).
2. **PD used less command effort than P** (0.118 against 0.143 rad²/s), but settled later and kept the
   same offset under disturbance.
3. **SMC had the lowest remaining error** under the constant disturbance: 0.0003, against 0.068 for P and PD,
   which is the predicted offset d/Kp. It also used the least nominal effort (0.091 rad²/s).
4. SMC pays with slower settling, and with about 0.9 s to return after the disturbance ends, against
   0.14 s (P) and 0.17 s (PD).
5. Integral action contributes the steady-state rejection in 3. **A PI controller was not evaluated**, and
   [may well do the same](control_design.md#what-this-smc-is-equivalent-to). Nothing here shows that SMC is
   better than PI, or better in general.

## Feedback latency

Ten open-loop steps of ±0.3 rad/s. The delay is where a line through the middle of the
resulting ramp crosses the starting value, in simulation time. Ground truth is
published at 30 Hz, so single values have an uncertainty of roughly ±20 ms.

| Quantity | Median | Clock |
|---|---|---|
| Command to robot rotation (ground truth) | 40.2 ms | simulation |
| Command to image change, by acquisition stamp | 25.0 ms | simulation |
| Command to image change, as seen by the controller | 36.9 ms | simulation |
| Age of the observation when used | 18.5 ms | simulation |
| Image processing | 6.3 ms | wall |

These are estimates of the response to a command step. They are not DDS transport latency, and they are not a
complete end-to-end delay of the feedback loop: the time from a new image to the next command is not included.
That the image appears to react before the robot is within the uncertainty.

The command-to-controller value, about 37 ms, is a little over one camera frame. It stayed at
31 to 56 ms in four extra steps with the Gazebo window open, at a real-time factor of 0.5 to 0.65. A slow
simulation is therefore not the same as a slow loop: both clocks slow down together.

## Application scenarios

Three runs per controller each. `teleop_silence` is manual driving and involves no controller: its nine
runs are nine repetitions of one watchdog test (the node happened to be set to SMC). Definitions and checks in
[`experiment.py`](../src/turtlebot3_color_follower/turtlebot3_color_follower/experiment.py).

| Scenario | What happens | Passes if |
|---|---|---|
| shared_autonomy | scripted operator drives and turns until the target is seen; takeover, align, approach, hold 5 s, override, reverse, re-arm | every transition happens, robot still in HOLDING (ground truth), motion follows commands, a held key has no effect at handback, no takeover while MANUAL |
| detector_silence | detector process killed during the approach (*synthetic*) | zero command ≤ 0.6 s, at rest, LOST, reacquired after the launch file restarts it |
| occlusion | a box is placed in front of the target (*physical*, in Gazebo) | no command after the first image without target, at rest, reacquired, override works in LOST |
| teleop_silence | operator messages stop while driving | zero command ≤ 0.6 s, at rest |
| target_moves | target jumps 0.6 m sideways | back in band, never lost |

The operator is a script that publishes on the teleop topic and calls the override service. The
keyboard program itself is tested separately, through a pseudo-terminal, in `test_nodes.py`.

### Stopping times

Wall clock, median [min, max], from the event:

| Event | Valid trials | First zero command [s] | First stationary sample [s] |
|---|---|---|---|
| Detector killed, 45-run set | 8/9 | 0.506 [0.491, 0.523] | 0.705 [0.628, 0.725] |
| Detector killed, recovery set | 15/15 | 0.504 [0.468, 0.521] | 0.718 [0.625, 1.135] |
| Target occluded | 9/9 | 0.047 [0.039, 0.142] | 0.286 [0.192, 0.376] |
| Teleop silent | 9/9 | 0.510 [0.504, 0.536] | 0.791 [0.741, 0.973] |

- The watchdog expires at 0.5 s. The zero command follows at the next 30 Hz tick, so it is often recorded slightly
  **after** 0.5 s: in 9 of 15 recovery runs, for example. The acceptance limit is 0.6 s, and all valid trials met it.
- *Stationary* means ground truth at or below 0.01 m/s and 0.02 rad/s. In every valid trial the robot then stayed
  stationary until the end of the 2 s window, so first and sustained rest coincide.
- `detector_silence_pd_1` is not valid for timing: perception was still down from the previous run, and the robot
  was never driving. It remains a failed trial.

### Corrected timing definitions

The runner used for the recordings had two wrong definitions. The raw samples are unaffected; the
corrected values are recomputed from them by `analyze_results.py`, and the runner is fixed for new recordings.

- `stop_after_sim_wall` held the *last nonzero* command and the *last moving* sample, one sample too early,
  and 0.0 if the robot had not been driving at all.
- `realign_time` was counted from 0.2 s after the target had been moved.

### Holding and target motion

- **Holding:** the robot moved 6.0 to 8.7 mm in the first second of HOLDING, while it came to rest. In
  the following 5 s it moved less than 0.1 mm.
- **Target moved 0.6 m sideways:** back in the band 0.55 s (P), 0.75 s (PD) and 1.05 s (SMC) after the movement
  (medians of three).

### Keyboard program

`tools/check_keyboard_demo.py` types the README key sequence into the real keyboard program, then
interrupts the motion node during an approach. All ten steps passed in one run
([output](../results/2026-12-16/keyboard_demo.txt)).

## Failures and what they led to

### Contact with furniture

`exploratory/table_leg_contact`: in an early run the straight line to the target passed a table leg. The robot
scraped along it, at about half the commanded speed, and fell back from APPROACHING to
ALIGNING four times before it reached HOLDING. The system has **no obstacle avoidance**; a clear
path is the operator's responsibility. The scenario now starts on a clear route and checks that the distance
travelled matches the commands.

### Detector that receives no images

A fault that seems to lie below this project's code. The Fast DDS subscription is the suspected cause; this is
not proven. After a detector process is
killed or frozen, it or its successor sometimes runs but never receives an image, while other
subscribers do. It appeared three times:

1. `exploratory/scenarios_detector_freeze`: the first scenario set simulated detector failure with
   SIGSTOP/SIGCONT. After the third freeze the detector stayed blind, every later run that needed
   perception failed (16 recorded failures), and the runner crashed on an empty trial. Response: the
   launch file restarts a dead detector, and the test kills it instead of freezing it.
2. `scenarios`: the complete set of 45 runs. In `detector_silence_p_3` the *restarted* detector was blind. That run
   and the next one, `detector_silence_pd_1`, failed. The other 43 passed. Response: the detector exits
   if a camera publisher exists but no image arrives for 5 s, and is restarted.
3. `detector_recovery`: the detector scenario repeated 15 times with three changes: that self-restart, a launch respawn
   delay of 2 s instead of 4 s, and a recovery limit of 45 s instead of 30 s to allow a second restart. All 15 passed, reacquiring the
   target after 4.74 s [3.53, 12.41] (wall clock). The shorter delay alone makes recovery faster, so compare
   the pass counts, not the times. In `detector_silence_smc_3` the fault occurred
   again and the robot recovered by itself after 12.4 s.

In every case the robot stopped and stayed stopped until perception returned.

## Perception

30 labelled camera frames, 15 with the target visible (1.0 to 5.1 m) and 15 without, at poses
chosen before looking at detector output. Labels come from simulator ground truth.

| Filter | Target found | False detections |
|---|---|---|
| saturation ≥ 200, circularity ≥ 0.60 (used) | 15/15 | 0/15 |
| saturation ≥ 200 only | 15/15 | 0/15 |
| saturation ≥ 100, circularity ≥ 0.60 | 15/15 | 2/15 |
| saturation ≥ 100 only | 15/15 | 3/15 |

The largest centroid error was 0.005. On this set the saturation threshold does the work, and
circularity adds nothing once it is in place. These are 30 frames from one lighting
condition in one simulated house; they say nothing about other environments.

## The original implementation

**Historical log.** `results/historical/final_session_2026-05-31.csv` was extracted by
`tools/extract_historical_log.py` from the log of the last session on the day the controller was
finished. It started seconds after the last build, and the installed code is identical to commit `f164593`.
It shows 26 switches from ALIGNING to APPROACHING in 65 s, an RMS error of 0.42 and no HOLDING.
Other sessions of that day did reach HOLDING.

**Re-run today.** `tools/record_baseline.py` ran the original nodes in the current simulation
(`results/2026-12-16/baseline`, three conditions, one run each):

| | Original | Now |
|---|---|---|
| Angular command while aligning | alternates around ±0.5 rad/s, 5 to 6 sign changes/s | smooth, no sign change |
| HOLDING | reverses at 0.03 m/s, re-approaches, repeats | stationary |
| Detector dies | last command repeated indefinitely | zero command within about 0.5 s |

([Figure](figures/before_after.png), illustrative only: its recordings start from different heading offsets.)

**What could not be reproduced.** The large oscillation of the historical session, and the feedback lag of
about 1.1 s that its log suggests, did not come back: not headless, not with the debug
window, not with the Gazebo window. Their cause is unknown. They are not claimed as a property of the
original controller, nor as something this version fixed. The computing environment had changed in between.

## Computing environment

### Verified on 2026-12-16

| | |
|---|---|
| Machine | Intel Core i7-8565U (4 cores, 8 threads), Intel UHD Graphics 620 |
| System | WSL2, kernel 6.18.58.1, Ubuntu 22.04.5; 8 processors, 8 GB memory limit (7.8 GiB visible), 4 GB swap |
| Rendering | D3D12 (Intel UHD Graphics 620), hardware accelerated, Mesa 23.2.1, OpenGL 4.1; Windows driver 31.0.101.2145 |
| Overrides | `LIBGL_ALWAYS_SOFTWARE` and `MESA_GL_VERSION_OVERRIDE` both commented out and unset |
| Software | ROS 2 Humble, Gazebo 11.10.2, Python 3.10.12, OpenCV 4.11.0, NumPy 1.26.4 |
| Middleware | default (Fast DDS, `rmw_fastrtps_cpp` 6.2.8); experiments ran with `ROS_LOCALHOST_ONLY=1` |

Gazebo's own rendering log confirms the D3D12 renderer for the last simulation session of that day, and
`environment.txt`, written just before the alignment trials, names the same renderer.

### What changed since the original project

The author later found that the laptop was rendering in software (llvmpipe, on the CPU), and changed the setup: new
graphics driver, hardware rendering, both overrides removed, WSL memory raised from 4 to 8 GB. How far
files on this machine date that:

- **Project build logs, 2026-05-06 to 05-31:** all 69 record `MESA_GL_VERSION_OVERRIDE=4.5`, the last
  one 22 s before the historical session was launched. None records `LIBGL_ALWAYS_SOFTWARE`.
- **Later build logs on the same machine, October 2026:** both variables are set. In December neither is.
- **Windows side:** the WSL limits and the installed driver date from 2026-11-30.

So the May setup certainly differed from today's. But **no file shows which renderer was active in May**: the build
shell need not be the shell that ran Gazebo, and llvmpipe can also be chosen without that variable.

### What the historical log can and cannot show

`tools/analyze_historical_log.py` finds that in the first 3.7 s the original node logged a constant, saturated
-0.6 rad/s, while the target's bearing in the image changed at only 7 % of that rate. A second stretch
gives 8 %, and in a third the bearing still moved against the command, which fits a lag. Possible explanations:

- the simulation ran far below real time;
- images arrived late or rarely;
- the robot did not follow its command, for example because a second program published `/cmd_vel`;
- near the image edge, the centroid of a partly visible target moves less than the target.

The log cannot decide between them. It has wall-clock times only, two samples per second, and no image stamps, simulation
time, odometry or publisher list.

This also matters for the 1.1 s. It is a correlation estimate on the **wall clock**. If simulation ran at a fraction
of real time, the same lag would be a fraction of 1.1 s in simulation time, which is what the simulated robot
experiences. **A slow simulation is not the same as a slow loop.** It becomes one only if parts of the loop run
on different clocks or fall behind, and the original design made that possible: its control timer and its derivative used
the wall clock, its images came on simulation time, and up to five images could queue.

### Computing limits and software defects

| Could have been amplified by a slow machine | Independent of the machine |
|---|---|
| size of the oscillation, slow convergence | last command repeated forever when perception stops |
| delayed feedback, queued images | no operator override during autonomy |
| irregular sampling, several control steps per image | reversing while HOLDING |
| derivative errors: zero for a repeated image, then a spike | no watchdog for teleop; no stop command at shutdown |
| | sliding surface unsuited to the plant: alternates at ±0.5 rad/s on today's setup too |

The right column was reproduced in the current environment or follows from the code. A faster
laptop does not fix it.

**Conclusion.** The old setup is a *plausible contributing factor* to the historical behaviour, not a demonstrated cause.
Software and environment changed together, so the historical and current results cannot be compared quantitatively. In
particular, 1.1 s (wall clock, correlation) and 40 ms (simulation time, command step) are different quantities, and
no improvement factor is derived from them.

### Does this affect the P, PD and SMC comparison?

There is no sign that it does. The comparison is internal to the current setup:

- All 30 trials ran in one uninterrupted session of about 11 minutes, with one simulation, detector, gain set and
  disturbance schedule, and the same five start poses. The order of controllers rotated.
- The controllers use image time stamps, and the metrics use simulation time, so speed of the machine does not
  enter directly.
- Real-time factor per controller, median: nominal P 0.81, PD 0.83, SMC 0.83; disturbed 0.81, 0.79, 0.77. The ranges
  overlap widely. No images were missing in any trial.
- The main result, offset d/Kp against none, follows from the model and was the same in all five trials.

CPU and GPU load were **not recorded**, so identical load is not claimed. The small difference in real-time
factor under disturbance cannot explain a remaining error 200 times smaller.

## Which code produced which data

The source was changed several times on 2026-12-16 and again for this release. Checksums exist for:

| Manifest | Covers |
|---|---|
| `environment.txt` | written just before the latency and alignment recordings |
| `scenarios_sha256.txt` | the 45 scenario runs |
| `detector_recovery_sha256.txt` | the 15 recovery runs |

`tuning`, `baseline` and `exploratory` have no manifest of their own, so their exact source cannot be established
independently. `environment.txt` does not list the launch files.

In the release, `controllers.py` and `vision.py` are **identical** to all three manifests. These differ:

| File | Change after the recordings |
|---|---|
| `supervisor.py` | close target goes straight from ALIGNING to HOLDING |
| `visual_servo_node.py` | no injected disturbance on a missed detection |
| `experiment.py`, `metrics.py` | corrected timing definitions |
| `color_detector_node.py`, `params.yaml`, `color_follower.launch.py` | self-restart, before the recovery runs (identical to their manifest) |

**The recordings were not repeated with the release version.** The two behavioural changes are covered by regression tests.
They do not affect the recorded results: in all 197,526 recorded samples there is no switch
from ALIGNING to APPROACHING with a target already close enough, and no disturbance on a missed detection.

## Limits of this evidence

- The release version has been tested automatically, but not run in Gazebo after the last corrections
  ([details](#which-code-produced-which-data)).
- One machine, one world, one target, static lighting, simulated camera and wheels.
- The controller comparison covers rotation only, at one distance, with one disturbance size.
- 3 runs per scenario and controller show that the behaviour is repeatable, not how often it fails.
