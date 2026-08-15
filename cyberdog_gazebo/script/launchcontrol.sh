#!/bin/bash

source /opt/ros/galactic/setup.bash
source install/setup.bash

# STREAM_LEARNER_WAIT_FOR_SIMULATOR_IPC
simulator_ipc_ready=false
for _attempt in $(seq 1 900); do
  if [[ -s /dev/shm/development-simulator &&
        -e /dev/shm/sem.robot2sim &&
        -e /dev/shm/sem.sim2robot ]]; then
    simulator_ipc_ready=true
    break
  fi
  sleep 0.1
done
if [[ "$simulator_ipc_ready" != true ]]; then
  echo "Timed out waiting for the current Gazebo simulator shared memory." >&2
  exit 1
fi

exec ros2 launch cyberdog_gazebo cyberdog_control_launch.py
