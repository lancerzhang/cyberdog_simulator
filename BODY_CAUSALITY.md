# Body-causality integration branch

This branch is the simulator side of Stream Learner's blank-slate body-causality experiment. It is based on the forked upstream simulator and retains only the physical integration needed by the experiment: the first-person camera, prone scene, raw joint-effort ingress, and the final-force safety layer.

The `legged_plugin` owns the last actuator decision. When bit 13 of `v11_joint_torque.s64_value` is set, it applies bounded velocity-opposing damping at the same layer as `SetForce`, enforces joint displacement and velocity limits, and publishes `v13_torque_safety` events. The SLV5 bridge transports pulses and telemetry but does not add another soft brake.

Protocol metadata carried by `v11_joint_torque`:

- bits 0-11: joints receiving exploratory effort;
- bit 12: residual-versus-replacement mode;
- bit 13: enable the final-force safety authority;
- `is_user`: causal action/episode identifier;
- `double_value`: per-action displacement cap in radians.

The historical V13 platform attempt remains on `failed/stream-learner-v13-platform`. Do not merge it into `main`; this branch replaces its learning/control ownership model while reusing the verified camera and simulator plumbing.
