# Engineering decisions

| # | Decision | Why | Cost or alternative |
|---|---|---|---|
| 1 | All decisions in ROS-free classes (`supervisor.py`, `controllers.py`, `vision.py`), thin nodes around them | every behaviour can be tested in milliseconds, including clock stalls | one more layer than a single node |
| 2 | One custom stamped message instead of three topics (`Bool`, `Float32`, `Float32`) | error, area and validity always belong to the same image; age can be checked | small interface package |
| 3 | `smc_controller_node` became `visual_servo_node` | it now runs any of three controllers | executable name changed |
| 4 | MANUAL state added next to WAITING | "operator drives, autonomy armed" and "operator has cancelled autonomy" must differ, otherwise an override is undone by the next detection | one more state |
| 5 | Override and re-arming are an explicit service, `/color_follower/set_autonomy` | `turtlebot3_teleop` publishes continuously, so a message on the teleop topic does not prove operator intent | needs `operator_teleop` or a service call |
| 6 | After autonomy, teleop must return to zero once before it is obeyed | a speed still set in the teleop program would otherwise move the robot at handback; expiry alone does not catch it, because the message is fresh | operator must press stop once |
| 7 | Watchdogs on the monotonic clock, measurements and controllers on ROS time | a stalled simulation must still stop the command; derivatives must not depend on simulation speed | two clocks to keep apart |
| 8 | One missed detection stops the command, three change the state | stopping is cheap and immediate; state changes should not flicker | brief pauses if detection flickers |
| 9 | Takeover needs 8 consecutive detections over at least 0.25 s | single false detections blocked the operator for 1.5 s in the original | about 0.3 s later takeover |
| 10 | Approach starts inside ±0.05 for 0.5 s, stops outside ±0.15 | replaces one 0.08 threshold that caused rapid switching | |
| 11 | HOLDING commands zero | "active braking" at -0.03 m/s made the robot back away and return in a cycle | |
| 12 | Temporal smoothing of the centroid removed | it mixed several images into one observation and added delay; centroid error on the test images is ≤ 0.005 without it | relies on clean segmentation |
| 13 | Image queue depth 1, debug image only when somebody subscribes | newest image matters, not every image | frames may be skipped under load |
| 14 | Hold threshold 3.5 % of the image (was 0.8 %) | the robot now stops about 1.5 m from the target; before, about 3 m | closer needs a check of the blob at the image edge |
| 15 | Own world file with the `gazebo_ros_state` plugin | ground truth and exact pose resets; same house model and physics settings | |
| 16 | Own signal handling instead of rclpy's | rclpy closes the context before the last stop command can be sent | |
| 17 | Disturbance added after controller saturation, inside the single `/cmd_vel` publisher | same input for every controller, not hidden by saturation, no competing publisher | total command can reach 0.75 rad/s |
| 18 | No depth estimate in the controller | depth only affects terms that are small in the tested conditions and treated as disturbance | the bound is not uniform over the field of view |
| 19 | Launch file restarts the detector; the detector exits if the camera publishes but no image arrives | a detector can run and be blind, seen three times in testing ([details](experiments.md#detector-that-receives-no-images)) | if Gazebo is paused, the detector restarts about every 8 s |
| 20 | When alignment completes on an already close target, go directly to HOLDING | passing through APPROACHING commanded up to 0.12 m/s for one image period, longer if perception stopped just then | added after the Gazebo recordings; [none of them contains this case](experiments.md#which-code-produced-which-data) |
| 21 | The injected disturbance is also suppressed on a missed detection | otherwise it would override the stop of decision 8 | same |

## Removed

- `color_detector.py`: older copy of the detector node, not referenced by any entry point or launch file.
- `smc_controller_node.py`: replaced, see 3. Both remain in git history at `f164593`.
