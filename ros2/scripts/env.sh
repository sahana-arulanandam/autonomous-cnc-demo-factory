# Source me: project ROS environment (isolated from the user's other ROS work).
export CNC_DEMO=/root/cnc_demo
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RCUTILS_COLORIZED_OUTPUT=0
[ -f $CNC_DEMO/ros2_ws/install/setup.bash ] && source $CNC_DEMO/ros2_ws/install/setup.bash
true
