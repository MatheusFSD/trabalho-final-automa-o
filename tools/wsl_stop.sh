#!/usr/bin/env bash
# Encerra a simulação (Gazebo, Nav2, RViz, nós de POI) rodando no chroot.
pkill -INT -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch' 2>/dev/null || true
sleep 4
for p in ruby gz rviz2 component_container_isolated parameter_bridge image_bridge \
         robot_state_publisher poi_spawner poi_collector; do
  pkill -9 -f "(^|/)$p( |$)" 2>/dev/null || true
done
pkill -9 -f '/opt/ros/jazzy/bin/ros2 launch' 2>/dev/null || true
echo STOPPED
