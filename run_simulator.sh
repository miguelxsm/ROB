export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=30
source /opt/ros/humble/setup.bash
# Usamos 'turtlebot3_world' porque el algoritmo Bug2 necesita obstáculos para probarse [cite: 76]
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py