#!/bin/bash

source /opt/ros/galactic/setup.bash
source install/setup.bash
# STREAM_LEARNER_SIMULATOR_IPC_GENERATION
if pgrep -f "(^|/)cyberdog_control([[:space:]]|$)" >/dev/null; then
  echo "A previous cyberdog_control process is still running; stop it before restarting Gazebo." >&2
  exit 1
fi
for simulator_state in \
  /dev/shm/development-simulator \
  /dev/shm/sem.robot2sim \
  /dev/shm/sem.sim2robot; do
  if [[ -e "$simulator_state" ]]; then
    rm -f -- "$simulator_state"
  fi
done
# STREAM_LEARNER_LCM_MULTICAST_CHECK
if ! ip -o link show dev lo | grep -Eq '<[^>]*MULTICAST[^>]*>' ||
  ! ip -4 route show 224.0.0.0/4 |
    grep -Eq '^224\.0\.0\.0/4[[:space:]]+dev[[:space:]]+lo([[:space:]]|$)'; then
  echo "CyberDog LCM multicast route is missing." >&2
  echo "Run: /home/user/stream-learner/scripts/configure_lcm_multicast.sh" >&2
  exit 1
fi
# STREAM_LEARNER_GAZEBO_PLUGIN_PATH
export GAZEBO_PLUGIN_PATH="$PWD/install/lib:/opt/ros/galactic/lib:${GAZEBO_PLUGIN_PATH:-}"
chmod +x src/cyberdog_simulator/cyberdog_gazebo/script/gazebolauncher.py

# ros2 launch cyberdog_gazebo gazebo.launch.py wname:=embodied_shapes
python3 src/cyberdog_simulator/cyberdog_gazebo/script/gazebolauncher.py ros2 launch cyberdog_gazebo gazebo.launch.py wname:=embodied_shapes use_lidar:=false paused:=false
