# D28 initial handoff — change record

Date: 2026-11-26

Base: the original user-uploaded `AERA-D27-FOR-REVIEW.zip`.

This package is a separate D28 working copy. It does not contain Git metadata
and no Git operation was performed. The original D27 upload was not modified.

## Changed paths

- `AERA-README.md`
- `doc/D27-MULTI-AP-STRESS.md`
- `doc/T11-A-AHCI-QEMU-DISK.md`
- `doc/D28-IPC-CAPABILITY-PLAN.md` (new)
- `run-qemu.sh` (preserve prior timestamped logs; remove destructive cleanup)

## Unchanged implementation

All kernel and ABI source files are byte-for-byte copied from the original D27
upload. No D28 IPC or capability implementation is claimed in this initial
package. Existing generated files, QEMU logs, ISO, firmware variables and the
persistent data disk are retained.

## Validation performed

- Original D27 archive integrity: passed before extraction.
- D27 verifier against the archived QEMU/debugcon pair: D25 PASS, D26 PASS,
  T11 PASS, D27 PASS.
- Shell syntax validation: run against all project shell scripts after the
  non-destructive log-retention edit.
- Source comparison: kernel and ABI source tree unchanged from D27 input.
- No Cargo build was run in the package-authoring environment; the user's
  separately supplied Fedora baseline output reports six ABI tests passed and
  the release kernel build completed successfully.

## Deliberate exclusions

No source, test, log or artifact was deliberately excluded from the D27 input
archive. The D28 ZIP has no `.git` directory. No SHA-256 manifest was generated
or updated during active development, per user instruction.
