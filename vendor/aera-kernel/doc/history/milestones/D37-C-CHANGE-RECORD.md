# D37-C change record — 2026-11-27

- Added monotonic subscription generations to prevent stale fan-out snapshots
  from updating counters or removing a newly registered subscription that
  reuses the same client PID.
- Changed client-exit cleanup to remove every subscription owned by that PID.
- Kept broker-exit cleanup generation-safe and explicitly tested closure of an
  active subscriber endpoint and invalidation of its delegated READ handle.
- Added deterministic in-kernel churn tests (eight repeated registration,
  delivery, dequeue and removal cycles), stale-handle checks, and replacement
  broker re-registration/delivery.
- Preserved ABI v4 and syscall numbers/layout; no shared-memory or direct Husk
  syscall path was introduced.
- Updated the D37-C acceptance and Fedora runbook. Runtime acceptance remains
  pending a Fedora 45 release build and QEMU run.
