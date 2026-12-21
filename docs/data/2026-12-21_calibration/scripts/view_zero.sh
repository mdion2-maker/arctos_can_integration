source /opt/ros/humble/setup.bash; source ~/arctos_ws/install/setup.bash
D=/tmp/claude-1000/s/949226423299/scratchpad
xacro ~/arctos_ws/install/arctos_description/share/arctos_description/urdf/arctos.xacro > $D/view.urdf
python3 $D/zero_joint_states.py $D/view.urdf &
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat $D/view.urdf)" &
rviz2 -d /tmp/claude-1000/s/949226423299/scratchpad/arctos_frame.rviz
kill %1 %2
