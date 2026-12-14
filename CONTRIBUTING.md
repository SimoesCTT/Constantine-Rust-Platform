# Contributing to Constantine

Thanks for your interest. Constantine is a bounded, mostly `no_std` Rust
robotics workspace with a fail-closed safety posture. Contributions that keep
that posture are welcome.

## Ground rules

- Keep buffers fixed-capacity / allocation-free in `no_std` crates unless a
  change explicitly justifies otherwise.
- Fail closed: invalid input, stale sensors, and non-finite values must
  reject, not guess.
- Do not overstate maturity. No hardware, HIL, or field claims without
  evidence; simulation is not qualification.
- Every behaviour change needs a test. Run the full suite before submitting:

```sh
cargo test --workspace
cargo build --workspace --release
python3 scripts/make-manifest.py   # regenerate SOURCE-MANIFEST.sha256
python3 scripts/verify-manifest.py
```

- Regenerate `SOURCE-MANIFEST.sha256` after any file change; CI checks it.
- Legacy/reference/vendored material (`legacy-source/`, `reference-scripts/`,
  `reference-aera/`, `patches/`, `vendor/`) keeps its own licence terms; do
  not relicense it.

## Licence

By contributing you agree your contribution is distributed under the
Constantine Source-Available Licence 1.0 (see `LICENSE` and `LICENSING.md`).
Note the Linux-distribution restriction: distributions need prior written
permission to package Constantine.
