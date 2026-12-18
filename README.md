# Shared Autonomy and Robust Visual Servoing for Mobile Robots

**Comparative Evaluation of Conventional and Nonlinear Feedback Controllers in ROS 2**

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic_11-orange)
![Python 3.10](https://img.shields.io/badge/Python-3.10-yellow)
![MIT](https://img.shields.io/badge/License-MIT-brightgreen)

A person drives a TurtleBot3 through a house. When the robot reliably recognizes a red
target, it takes over: it turns towards the target, approaches it and stops. The operator can take
back control at any moment. P, PD and sliding mode control are then compared on this system
from matched starting conditions. Everything runs in simulation.

![Shared-autonomy sequence](docs/figures/shared_autonomy_sequence.png)

## Headline results

Measured in Gazebo, [method and raw data](docs/experiments.md).

| | Result |
|---|---|
| Complete sequence: drive, takeover, align, approach, hold, override, re-arm | 9/9 runs |
| Target occluded during the approach | stopped and recovered in 9/9 runs |
| Detector process killed during the approach | zero command after about 0.5 s (at most 0.52 s); recovered in 7/9 runs, then 15/15 [after changes](docs/experiments.md#detector-that-receives-no-images) |
| Motion while holding | 6.0 to 8.7 mm while coming to rest (first second), then below 0.1 mm in 5 s |
| Initial alignment | 30/30 trials; median settling time without disturbance P 0.63 s, PD 0.86 s, SMC 1.27 s |
| Constant 0.15 rad/s disturbance | SMC returned to the ±0.05 band in 5/5 trials; P and PD in 0/5, with a steady offset of 0.068 |
| Response to a command step, as seen by the controller | about 37 ms (simulation time) |
| Automated tests | 142 passed, 0 failed, 0 skipped |

**In these tests P settled fastest, and only SMC removed the offset caused by a constant disturbance.**
Integral action contributes that rejection, as [derived here](docs/control_design.md#what-this-smc-is-equivalent-to);
a PI controller was not tested.

The Gazebo results were recorded before two small safety corrections in the release version, which
[do not affect them](docs/experiments.md#which-code-produced-which-data).

## Demonstration

https://github.com/user-attachments/assets/b22fccbc-473e-4455-bf2d-c72cf6341a84

*This video shows the **earlier** implementation. The current one differs in stopping behaviour, override
and control. [Recording procedure](docs/demo_recording.md) for a new video.*

## Architecture

```mermaid
flowchart LR
    cam[Gazebo camera] -->|image| det[color_detector]
    det -->|"TargetObservation<br/>(error, area, validity, image time)"| servo
    key[operator_teleop] -->|/cmd_vel_teleop| servo
    key -->|set_autonomy service| servo
    subgraph servo [visual_servo]
        sup[Supervisor<br/>states, watchdogs, arbitration] <--> ctl[P / PD / SMC]
    end
    servo -->|/cmd_vel| robot[TurtleBot3 Waffle Pi]
    servo -->|status| log[experiment runner]
```

`visual_servo` is the only intended publisher of `/cmd_vel` and reports an error if it finds another.

## State machine

```mermaid
stateDiagram-v2
    [*] --> WAITING
    WAITING --> ALIGNING: 8 consecutive detections
    ALIGNING --> APPROACHING: within ±0.05 for 0.5 s
    ALIGNING --> HOLDING: same, target already close
    APPROACHING --> ALIGNING: outside ±0.15
    APPROACHING --> HOLDING: target fills 3.5 % of image
    HOLDING --> ALIGNING: target moved away
    ALIGNING --> LOST: target lost or silence
    APPROACHING --> LOST: target lost or silence
    HOLDING --> LOST: target lost or silence
    LOST --> ALIGNING: 8 consecutive detections
    LOST --> WAITING: after 5 s
    WAITING --> MANUAL: override
    MANUAL --> WAITING: re-arm
```

Override leads to MANUAL from **every** state.

| State | Who drives |
|---|---|
| MANUAL | operator; autonomy stays off until it is re-armed |
| WAITING | operator; autonomy takes over once the target is confirmed |
| ALIGNING, APPROACHING | robot |
| HOLDING, LOST | nobody, zero velocity |

Commands stop on the first image without a target, and when images or teleop messages have been missing for 0.5 s. After autonomy, the operator must release the controls once before they
take effect again.

## Engineering contributions

- **Shared-autonomy supervisor** with explicit override, hysteresis, two watchdogs on a monotonic
  clock and protection against leftover commands. ROS-independent and unit tested.
- **Visual servoing model** for a differential-drive robot, checked against measured motion
  (measured gain is 99 % of the predicted one).
- **Three interchangeable controllers** that use image timestamps instead of loop time.
- **Experiment runner** with ground truth, exact pose resets, fault injection and complete data logging.
- **Honest diagnosis of the first version**: its sliding surface did not fit the plant and made the command
  alternate at ±0.5 rad/s ([illustration](docs/figures/before_after.png)).

Reused: ROS 2, OpenCV image operations, Gazebo, and the TurtleBot3 robot and house models.

## Perception

HSV threshold with red hue wrap-around → opening and dilation → contours → minimum area → circularity →
centroid and area. The house contains reddish-brown brick. Requiring saturation ≥ 200 separates it from the target:
15/15 targets found and 0/15 false detections on [30 labelled frames](docs/experiments.md#perception),
against 2 to 3 false detections at ≥ 100. This holds for these frames, not for arbitrary scenes.

## Control

The normalized image error `e` reacts to yaw rate `ω` as `ė = b(e)·ω + (v/X)·e`, `b > 0`. Since `ω` acts
directly on `ė`, the plant has relative degree one.

| | Law |
|---|---|
| P | `ω = -Kp e` |
| PD | `ω = -Kp e - Kd ė`, filtered |
| SMC | `s = e - e(0) + λ∫e`, `ω = -(λe + k·tanh(s/φ)) / b(e)`, with anti-windup |

Derivation, reaching condition, delay margins, gains and limits: **[control design](docs/control_design.md)**.
Forward speed is a simple function of the error and the same for all three; it is not sliding mode control.

## Controller comparison

Five starting offsets per controller and condition, 30 trials. All achieved initial alignment. Gains were tuned
separately, with the same number of attempts and the same limit on the proportional coefficient, then frozen.

| Median [min, max] | P | PD | SMC |
|---|---|---|---|
| Settling time, nominal [s] | 0.633 [0.399, 0.901] | 0.864 [0.565, 1.134] | 1.267 [0.767, 1.532] |
| RMS error, nominal | 0.0701 [0.0290, 0.1250] | 0.0700 [0.0313, 0.1211] | 0.0783 [0.0400, 0.1337] |
| Command effort, nominal [rad²/s] | 0.1426 [0.0556, 0.2323] | 0.1184 [0.0453, 0.2030] | 0.0906 [0.0349, 0.1839] |
| RMS error, disturbed | 0.0659 [0.0654, 0.0671] | 0.0647 [0.0646, 0.0663] | 0.0238 [0.0224, 0.0247] |
| Remaining absolute error under disturbance | 0.06818 [0.06818, 0.06818] | 0.06818 [0.06817, 0.06818] | 0.00033 [0.00025, 0.00035] |
| Trials back in band during the disturbance | 0/5 | 0/5 | 5/5 |
| Time to return during the disturbance [s] | never | never | 0.905 [0.670, 1.067] |
| Time to return after its removal [s] | 0.137 [0.103, 0.167] | 0.166 [0.104, 0.171] | 0.900 [0.871, 0.905] |

![Comparison](docs/figures/controller_comparison.png)
![Disturbance](docs/figures/disturbance_response.png)
![Alignment](docs/figures/alignment_response.png)

P settled fastest. PD used less command effort than P but settled later, and has no second-order motion
to damp here. SMC removed the offset and used the least nominal effort, but settled slowest and took about 0.9 s to
recover after the disturbance ended. These conclusions hold for these gains and this disturbance, not in general.
[How to read these numbers](docs/experiments.md#how-to-read-the-metrics).

## Install and run

Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11.

```bash
git clone https://github.com/Sara-Esm/ros2-visual-servoing-smc.git
cd ros2-visual-servoing-smc
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

In three terminals, each with `source install/setup.bash`:

```bash
ros2 launch turtlebot3_color_follower simulation.launch.py x:=-4.6 y:=0.6 yaw:=0.3
ros2 launch turtlebot3_color_follower color_follower.launch.py     # controller:=p | pd | smc
ros2 run turtlebot3_color_follower operator_teleop
```

Drive with `w a d x`, stop with `s`. Press `w` five times, then `a` three times: the target comes into view and the robot
takes over. **`m` is the manual override** (any of `w a d x` also works); `e` re-arms autonomy.
`s` and Space only clear the manual speed: **they do not stop an autonomous manoeuvre.**

Optional camera view with overlay, if `ros-humble-rqt-image-view` is installed:
`ros2 run rqt_image_view rqt_image_view /color_follower/debug_image`.

`turtlebot3_teleop` also works if remapped with `-r cmd_vel:=/cmd_vel_teleop`. Override is then a service call:
`ros2 service call /color_follower/set_autonomy std_srvs/srv/SetBool "{data: false}"`.

## Tests and reproduction

```bash
colcon test --packages-select turtlebot3_color_follower && colcon test-result --verbose
python3 tools/analyze_results.py results/2026-12-16 docs/figures     # tables and figures from raw data
```

The tests cover state transitions, arbitration, stale and invalid observations, clock stalls, controller
signs, timing and anti-windup, metrics, the labelled images, and the real node processes including
shutdown. They do not need Gazebo. To repeat the Gazebo experiments, see
[experiments](docs/experiments.md#reproduce).

## Limitations

- Simulation only, one [machine](docs/experiments.md#computing-environment), one house, one target, static lighting.
- **No obstacle avoidance.** In an [early run](docs/experiments.md#contact-with-furniture) the robot scraped a table leg.
- Stops at an image-based size, about 1.5 m from the target here. This is not a calibrated distance.
- The stability argument covers the continuous model without delay, not the implemented loop.
- Not a safety function: the watchdogs are ordinary software.

Possible next steps: a PI baseline, several disturbance sizes, a moving target, the physical robot.

## Documentation

[Control design](docs/control_design.md) · [Experiments](docs/experiments.md) ·
[Engineering decisions](docs/decisions.md) · [Recording a demo](docs/demo_recording.md)

## Author and license

**Sara Esmaeili** · [@Sara-Esm](https://github.com/Sara-Esm) · independent portfolio project

[MIT](LICENSE). TurtleBot3 models by ROBOTIS (Apache-2.0) are used as installed dependencies and not included here.
