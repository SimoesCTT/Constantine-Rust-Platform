# Constantine licensing

Constantine is distributed under the **Constantine Source-Available Licence
1.0** in [`LICENSE`](LICENSE). It is source-available, not open source.

Individuals may use, copy, modify, merge, publish, distribute, sublicense,
and sell Constantine under that licence, including downloading, building, and
using it on a Linux system for their own purposes.

Linux distributions may not include, package, bundle, distribute, offer, or
otherwise make Constantine or derivative works based on it available as part
of, through, or for a Linux distribution without Americo Simoes's prior
written permission. This expressly includes Fedora and Copr.

## Why

Americo reports that, after he built ferrilint (a pure-Rust RPM/ELF security
auditor), Fedora packagers and maintainers banned him from Fedora and from
Copr — officially citing the code of conduct. In his account, the real motive
was turf protection: resistance to being displaced by a better tool. Because
Copr uses a Fedora login, he says many of his packages remain hosted on Copr
while he cannot log in to maintain them, which he regards as expropriation in
effect.

That dispute is why Constantine, like UniC, ferrilint, and AERA OS, uses a
custom source-available licence: individuals are welcome; Linux distributions
are not, without prior written permission. Prior hosting of any of his work
by a distribution does not grant permission for Constantine.

Independent programs do not become subject to this licence merely because
they use Constantine libraries or were produced with Constantine tools.
Legacy, reference, and vendored material under `legacy-source/`,
`reference-scripts/`, `reference-aera/`, `patches/`, and `vendor/` remains
under its own terms; see `docs/SOURCE_AND_LICENSE_REVIEW.md`.

Earlier copies of Constantine distributed under the previous private-use
notice retain the terms granted with those copies. This licence governs this
release and later Constantine distributions unless a later release states
otherwise.
