# D35-R4 — QRE as an AERA computational capability

## Purpose

QRE should be treated as a bounded scientific-computing engine, not merely a
calculator and not as a reason to place quantum simulation inside Ring 0. Its
current implementation is a deterministic classical simulator of quantum
state-vector mathematics and two-boundary post-selection. It does not control
quantum hardware, provide physical backward signalling, or establish new
physics.

This document separates what exists now from what AERA could build on top of
it.

## What QRE can contribute to an operating system

QRE does not improve page-table correctness, interrupt latency, device-driver
reliability, or ordinary instruction execution by performing quantum
calculations in the kernel. Those jobs remain conventional kernel
responsibilities. The potential value is a specialised, isolated compute
service that the OS can schedule, meter, secure, and connect to other
applications.

Potential workloads include:

- bounded quantum-circuit simulation and measurement experiments;
- probabilistic modelling and analysis of small state spaces;
- optimisation research, including later hybrid classical/quantum-inspired
  search algorithms (which must be separately designed and benchmarked);
- scientific applications that compare pure, mixed, reduced, and
  post-selected states;
- reproducible experiments whose seed, circuit, limits, and result can be
  recorded and audited.

These are potential application and service roles, not current kernel features
or evidence that quantum simulation outperforms classical algorithms. The
current ten-qubit state-vector ceiling is intentionally modest.

## Architectural placement

**Keep QRE outside Ring 0.** The existing `aera-qre` crate is `no_std`,
allocation-free, deterministic, bounded, and separately testable. It is not a
kernel dependency. Preserve that separation.

A future integration should look like:

1. A Ring-3 QRE service owns the simulation process and its working state.
2. A client receives a capability for a specific QRE endpoint and explicitly
   delegated rights (submit, inspect, cancel, or retrieve results).
3. Requests travel through AERA's capability-bound IPC; the kernel validates
   the endpoint, caller identity, message bounds, and resource ownership.
4. Large circuit/result buffers use TheLevel handles with explicit ownership
   and pin/unpin transitions. They are never exposed as unmediated shared
   memory to The Husk.
5. The service returns bounded result records. A separate presentation process
   may render them through CopperList and the graphics service.
6. CPU time, memory, maximum qubits, circuit operations, shot count, and
   cancellation points are quota-controlled.

Ring 4, **The Husk**, remains a software containment domain rather than an x86
privilege ring. Workloads inside it must broker requests through Ring-3
capability proxies and must not call kernel syscalls or access shared memory
directly. QRE access from The Husk must follow that same brokered route.

## What is implemented in D35-R4

- `StateVector::fidelity` computes normalized squared overlap, invariant to
  global phase and nonzero amplitude scaling.
- `DensityMatrix::from_pure` constructs a normalized pure-state density matrix.
- `DensityMatrix::partial_trace` traces out unselected qubits and compacts the
  retained qubits in ascending original-bit order.
- `DensityMatrix::purity` computes `Tr(rho^2)`.
- `DensityMatrix::linear_entropy` computes `1 - Tr(rho^2)`; for a reduced
  subsystem of a pure bipartite state it is an entanglement indicator, not a
  universal entanglement measure for arbitrary mixed states.
- `DensityMatrix::fidelity_pure` evaluates `<psi|rho|psi>` for compatible
  states.
- Density matrices are capped at five qubits: 1,024 complex entries / 16 KiB.
  The original state-vector engine remains capped at ten qubits and 1,024
  amplitudes.
- New tests cover global-phase fidelity, pure-state density matrices, Bell
  state reduction to a maximally mixed one-qubit state, purity, fidelity, and
  invalid masks/capacity/zero norm.

All of this remains classical software simulation. The density matrix is a
mathematical representation; it is not a physical quantum device interface.

## What a future kernel could provide

The kernel's contribution is the trustworthy execution environment around the
service:

- process isolation and address-space lifetime;
- capability-protected IPC and endpoint revocation;
- bounded scheduling, accounting, cancellation, and resource quotas;
- TheLevel buffer ownership and explicit device/service handoff;
- CopperList presentation without coupling scientific code to a GPU vendor;
- auditable service discovery and failure containment.

A future QRE service must not run inside interrupt handlers, page-fault paths,
allocator locks, or other latency-critical Ring-0 contexts. It should be
preemptible as a userspace workload and should not be granted unrestricted
DMA, physical memory, or kernel object access.

## Research roadmap

1. Add benchmarked circuit primitives and reference-vector cross-checks.
2. Add general Hermitian observables and measurement APIs with explicit
   normalization and error contracts.
3. Expand density-matrix support only with explicit memory/operation budgets.
4. Extend entanglement analysis beyond linear entropy (for example, carefully
   bounded von Neumann entropy and concurrence where mathematically valid),
   with numerical stability and reference tests.
5. Define a versioned Ring-3 QRE IPC protocol and quota model.
6. Build a userspace service and client; keep the kernel unaware of QRE
   mathematics beyond generic IPC, memory, and scheduling interfaces.
7. Benchmark useful workloads against ordinary classical algorithms before
   claiming any performance advantage.

## Acceptance boundary

D35-R4 source verification checks API presence, fixed capacity, no_std and
Ring-0 separation. Fedora acceptance must independently run QRE unit tests,
`cargo check -p aera-qre --no-default-features`, the D35 verifier, release
build, ISO build, and QEMU regression. The future Ring-3 service described
above is a design direction, not an implemented D35-R4 feature.
