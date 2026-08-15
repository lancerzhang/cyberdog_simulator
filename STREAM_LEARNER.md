# Stream Learner CyberDog platform fork

This fork is the versioned simulator platform used by
[`stream-learner`](https://github.com/lancerzhang/stream-learner).

The `stream-learner/v13-platform` branch contains the maintained Gazebo
world, launch, camera, torque-safety, and teacher-command changes.  The
Stream Learner repository owns the learning runtime and ROS bridge; this
repository owns all source changes below `cyberdog_simulator`.

For a reproducible build, use the exact commit recorded by Stream Learner's
`cyberdog_overlay/cyberdog_sim.repos` manifest.  Do not commit ROS build,
install, or log directories.
