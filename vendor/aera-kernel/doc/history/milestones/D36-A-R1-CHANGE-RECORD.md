# D36-A-R1 change record — Caps Lock self-test correction

**Status:** source correction implemented; Fedora Rust build and QEMU runtime acceptance pending.

## Defect found in D36-A

The first D36-A boot self-test expected Caps Lock to turn off when its break/release scan code arrived. That expectation was incorrect: the lock state is latched and changes on a fresh make transition, not on release. The decoder's `caps_down` guard already implemented this behaviour; the self-test incorrectly rejected it.

## Correction

- Verify the first Caps Lock make toggles the state on.
- Verify a typematic make while held does not toggle it again.
- Verify the break/release leaves the latched state on.
- Verify a subsequent fresh make after release toggles it off.
- Extend the source verifier and update the technical and acceptance documentation.

## Acceptance

Run `bash scripts/verify-d36-input.sh`, then `./scripts/mkiso.sh` and `./run-qemu.sh`. The kernel must pass `[INPUT]` and continue into the existing regression suite. A successful source verifier alone is not runtime acceptance.
