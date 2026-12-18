# Recording the demonstration

The video in the README shows the **earlier** implementation. To record the current one:

| Terminal | Command |
|---|---|
| 1 | `ros2 launch turtlebot3_color_follower simulation.launch.py x:=-4.6 y:=0.6 yaw:=0.3` |
| 2 | `ros2 launch turtlebot3_color_follower color_follower.launch.py` |
| 3 | `ros2 run rqt_image_view rqt_image_view /color_follower/debug_image` (optional, needs `ros-humble-rqt-image-view`) |
| 4 | `ros2 run turtlebot3_color_follower operator_teleop` (shows the state) |
| 5 | `ros2 topic echo /color_follower/status --field cmd_angular` (optional) |

Arrange Gazebo on the left, the camera view top right and terminal 4 below it.
This start pose faces the brick wall, with the target out of view and a clear path to it.

| Step | Do | Viewer should see |
|---|---|---|
| 1 Manual navigation | `w` five times, wait 3 s | robot drives, WAITING, no detection on the bricks |
| 2 Acquisition | `a` three times | robot turns left, green contour appears |
| 3 Takeover | nothing | ALIGNING |
| 4-5 Align, approach | nothing | APPROACHING, sphere centred and growing |
| 6 Hold | wait 5 s | HOLDING, robot still |
| 7 Override | `m`, then `x` five times | MANUAL, robot reverses, no takeover although the target is visible |
| 8 Re-arm | `s`, `e` | autonomy resumes |
| 9 Target loss | in Gazebo, drag a box in front of the sphere during the approach | LOST, robot stops; remove it and it continues |

Keep it under 90 seconds. State the real-time factor if the video is sped up.
