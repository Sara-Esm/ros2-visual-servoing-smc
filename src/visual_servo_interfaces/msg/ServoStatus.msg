# Published with every velocity command, for operators and experiment logging.
std_msgs/Header header                  # stamp = ROS time at publication
string state                            # MANUAL WAITING ALIGNING APPROACHING HOLDING LOST
string controller                       # p | pd | smc
string reason                           # why the last state transition happened
builtin_interfaces/Time source_stamp    # image stamp of the observation behind this command
float32 observation_age                 # header.stamp - source_stamp [s]
bool detected
float32 error
float32 area
float32 angular_feedback                # saturated controller output [rad/s]
float32 disturbance                     # injected experiment disturbance [rad/s], normally 0
float32 cmd_linear                      # final command [m/s]
float32 cmd_angular                     # final command [rad/s]
