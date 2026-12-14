# Security policy

Constantine is safety-adjacent robotics software: a fail-closed command
router, bounded buffers, and sensor-freshness checks. It is an integrated
software foundation, **not** a certified safety system, and must not be
relied on as one.

If you find a way to make Constantine accept stale/non-finite sensor data,
overflow a bounded buffer, bypass the fail-closed router, or otherwise fail
open, please report it privately to the repository owner via GitHub
(SimoesCTT) rather than opening a public issue with exploit details. Include
a minimal reproduction (crate, API, inputs) if you can.

Please do not test against physical robots or actuators you do not own.
