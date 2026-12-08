# Source inventory and licensing review

The supplied `Modules.zip` contains 1,675 ZIP entries (approximately 66 MB uncompressed) and ROS/catkin + CMake package manifests across FAST_LIO, communication, UAV/UGV control, swarm planning, trajectory planning, sensor/detection, and message packages.

Observed manifest declarations include:
- FAST_LIO package metadata declares BSD, and its directory includes a `LICENSE` file.
- FAST_LIO build manifest depends on ROS/catkin, Eigen, PCL, Python libraries, and generated ROS messages.
- `Modules/ego_planner_swarm/drone_detect` includes a license file.
- Some package metadata contains unresolved/ambiguous declarations such as `TODO` and `Aomv`; do not assume a uniform license across all files.

This bootstrap preserves the supplied archive at `legacy-source/Modules.zip` without compiling or redistributing its implementation as part of the Rust crates. This document is not legal advice. Before code translation or external distribution, inspect the archive's root LICENSE, all component LICENSE files, authorship/attribution and dependency licenses. The AERA source archive also needs its own license review.

## Rewrite rule

A clean-room Rust implementation may reuse documented behavior and algorithm concepts, but if source implementation is translated or derived, preserve applicable notices and satisfy the source component's license. Avoid mass renaming that erases provenance.

## Detailed inventory generated from the supplied archive

- 34 ROS `package.xml` manifests were found. Their package names, versions, declared license tags, direct package-root license-file findings and dependency counts are recorded in `source-package-manifest.tsv` and the generated `LEGACY_PACKAGE_INVENTORY.md`. The simple inventory filter flags 21 declarations (TODO/Aomv/missing/unknown) for further review.
- The ZIP scan found two component `LICENSE` files by the exact filename patterns `LICENSE`, `LICENSE.txt`, or `LICENSE.md`: FAST_LIO and ego_planner_swarm/drone_detect. This is not a guarantee that other code has no license terms; it signals that review remains incomplete.
- 99 non-directory source files were present in `Scripts.zip`. The extracted reference tree preserves executable bits for the 98 shell scripts and includes the original archive at `legacy-source/Scripts.zip`. `reference-scripts-manifest.tsv` records byte lengths and SHA-256 checksums for those entries.
- Input archive checksums are recorded in `INPUT_ARCHIVE_SHA256SUMS.txt`.

## AERA source selection

The selected AERA `kernel/src/ipc.rs`, `kernel/src/capability.rs`, and `AERA-README.md` excerpts in `reference-aera/` are sourced from the supplied AERA-Linux-L2-B-D37CR7-BUILD-FIX5/AERA-NMI-TESTFIX path. The complete AERA zip is not embedded in this package because it contains large build-output trees; the selected excerpts are reference only and do not alter the kernel or FerriFirm.


## 0.5.0 spatial subsystem review

The new spatial crate contains original Rust source and uses only existing workspace-local `constantine-types` plus the already-approved `libm 0.2` dependency. No ROS, C/C++, FFI, or new third-party dependency was introduced. This source review is not a substitute for a full project-wide legal review of preserved legacy archives.
