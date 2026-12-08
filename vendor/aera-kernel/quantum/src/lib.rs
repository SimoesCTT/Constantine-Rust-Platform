#![no_std]
//! AERA Quantum / Retrocausal Engine (QRE), bounded state-vector research core.
//!
//! This crate is `no_std`, allocation-free, deterministic, and intentionally
//! small. It models ordinary quantum amplitudes and post-selection using two
//! boundary conditions. It does not implement physical backward signalling or
//! interface with quantum hardware.

use core::f64::consts::FRAC_1_SQRT_2;

pub const MAX_QUBITS: usize = 10;
pub const MAX_AMPLITUDES: usize = 1 << MAX_QUBITS;
pub const MAX_CIRCUIT_OPS: usize = 256;
pub const MAX_SHOTS: u32 = 4096;
/// Density matrices are capped at five qubits (1,024 complex entries / 16 KiB).
pub const MAX_DENSITY_QUBITS: usize = 5;
pub const MAX_DENSITY_ELEMENTS: usize = 1 << (2 * MAX_DENSITY_QUBITS);
const UNITARY_TOLERANCE: f64 = 1.0e-10;
const EPSILON: f64 = 1.0e-12;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

impl Complex {
    pub const ZERO: Self = Self { re: 0.0, im: 0.0 };
    pub const ONE: Self = Self { re: 1.0, im: 0.0 };
    pub const I: Self = Self { re: 0.0, im: 1.0 };

    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }
    pub fn norm_sqr(self) -> f64 {
        self.re * self.re + self.im * self.im
    }
    pub fn conjugate(self) -> Self {
        Self::new(self.re, -self.im)
    }
    pub fn scale(self, factor: f64) -> Self {
        Self::new(self.re * factor, self.im * factor)
    }
    pub fn mul(self, rhs: Self) -> Self {
        Self::new(
            self.re * rhs.re - self.im * rhs.im,
            self.re * rhs.im + self.im * rhs.re,
        )
    }
    pub fn add(self, rhs: Self) -> Self {
        Self::new(self.re + rhs.re, self.im + rhs.im)
    }
    pub fn sub(self, rhs: Self) -> Self {
        Self::new(self.re - rhs.re, self.im - rhs.im)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QreError {
    InvalidQubitCount,
    QubitOutOfRange,
    InvalidBasisIndex,
    ZeroNorm,
    NonFiniteAmplitude,
    ZeroPostSelectionProbability,
    InvalidProbability,
    InvalidObservableMask,
    InvalidShotCount,
    InvalidUnitary,
    IncompatibleState,
    CircuitFull,
}

/// Fixed-capacity state vector. The fixed array makes the memory ceiling
/// explicit: at most 1,024 complex amplitudes (16 KiB of amplitude storage).
#[derive(Clone)]
pub struct StateVector {
    qubits: usize,
    amplitudes: [Complex; MAX_AMPLITUDES],
}

impl StateVector {
    pub fn zero(qubits: usize) -> Result<Self, QreError> {
        if qubits > MAX_QUBITS {
            return Err(QreError::InvalidQubitCount);
        }
        let mut state = Self {
            qubits,
            amplitudes: [Complex::ZERO; MAX_AMPLITUDES],
        };
        state.amplitudes[0] = Complex::ONE;
        Ok(state)
    }

    pub fn basis(qubits: usize, index: usize) -> Result<Self, QreError> {
        let mut state = Self::zero(qubits)?;
        if index >= state.dimension() {
            return Err(QreError::InvalidBasisIndex);
        }
        state.amplitudes[0] = Complex::ZERO;
        state.amplitudes[index] = Complex::ONE;
        Ok(state)
    }

    pub const fn qubits(&self) -> usize {
        self.qubits
    }
    pub const fn dimension(&self) -> usize {
        1usize << self.qubits
    }
    pub fn amplitudes(&self) -> &[Complex] {
        &self.amplitudes[..self.dimension()]
    }

    pub fn set_amplitude(&mut self, index: usize, value: Complex) -> Result<(), QreError> {
        if index >= self.dimension() {
            return Err(QreError::InvalidBasisIndex);
        }
        if !finite(value.re) || !finite(value.im) {
            return Err(QreError::NonFiniteAmplitude);
        }
        self.amplitudes[index] = value;
        Ok(())
    }

    pub fn norm_sqr(&self) -> f64 {
        self.amplitudes().iter().map(|a| a.norm_sqr()).sum()
    }

    pub fn normalize(&mut self) -> Result<(), QreError> {
        let norm = self.norm_sqr();
        if !finite(norm) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if norm <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let scale = 1.0 / sqrt(norm);
        let dimension = self.dimension();
        for amplitude in &mut self.amplitudes[..dimension] {
            *amplitude = amplitude.scale(scale);
        }
        Ok(())
    }

    /// Born probability for a basis outcome. The state need not already be
    /// normalized; invalid/zero total norm is rejected explicitly.
    pub fn probability(&self, basis_index: usize) -> Result<f64, QreError> {
        if basis_index >= self.dimension() {
            return Err(QreError::InvalidBasisIndex);
        }
        let total = self.norm_sqr();
        if !finite(total) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if total <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        Ok(self.amplitudes[basis_index].norm_sqr() / total)
    }

    /// Squared, normalized state overlap |<self|other>|^2.
    /// Both states may be unnormalized, but must have finite nonzero norms.
    pub fn fidelity(&self, other: &StateVector) -> Result<f64, QreError> {
        if self.qubits != other.qubits {
            return Err(QreError::IncompatibleState);
        }
        let left_norm = self.norm_sqr();
        let right_norm = other.norm_sqr();
        if !finite(left_norm) || !finite(right_norm) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if left_norm <= EPSILON || right_norm <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let left_scale = 1.0 / sqrt(left_norm);
        let right_scale = 1.0 / sqrt(right_norm);
        let mut overlap = Complex::ZERO;
        for index in 0..self.dimension() {
            overlap = overlap.add(
                self.amplitudes[index]
                    .scale(left_scale)
                    .conjugate()
                    .mul(other.amplitudes[index].scale(right_scale)),
            );
        }
        let fidelity = overlap.norm_sqr();
        if !finite(fidelity) {
            return Err(QreError::NonFiniteAmplitude);
        }
        Ok(fidelity.clamp(0.0, 1.0))
    }

    /// Expectation value of a product of Pauli-Z operators selected by `mask`.
    /// Bit q selects Z on qubit q; a zero mask is the identity observable.
    /// The state may be unnormalized, but must have finite nonzero norm.
    pub fn expectation_pauli_z(&self, mask: u16) -> Result<f64, QreError> {
        let valid_mask = (1u16 << self.qubits) - 1;
        if mask & !valid_mask != 0 {
            return Err(QreError::InvalidObservableMask);
        }
        let norm = self.norm_sqr();
        if !finite(norm) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if norm <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let mut expectation = 0.0;
        for (basis, amplitude) in self.amplitudes().iter().enumerate() {
            let odd_parity = ((basis as u16 & mask).count_ones() & 1) != 0;
            let sign = if odd_parity { -1.0 } else { 1.0 };
            expectation += sign * amplitude.norm_sqr();
        }
        let value = expectation / norm;
        if !finite(value) {
            return Err(QreError::NonFiniteAmplitude);
        }
        Ok(value)
    }

    /// Expectation of a tensor-product Pauli observable. `x_mask` selects X
    /// on each set bit and `z_mask` selects Z; a bit set in both masks denotes
    /// Y. The returned complex value is normalized by the state's total norm.
    /// This evaluates a bounded O(2^n) state-vector sum without allocation.
    pub fn expectation_pauli(&self, x_mask: u16, z_mask: u16) -> Result<Complex, QreError> {
        let valid_mask = (1u16 << self.qubits) - 1;
        if (x_mask | z_mask) & !valid_mask != 0 {
            return Err(QreError::InvalidObservableMask);
        }
        let norm = self.norm_sqr();
        if !finite(norm) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if norm <= EPSILON {
            return Err(QreError::ZeroNorm);
        }

        let flip_mask = x_mask as usize;
        let mut sum = Complex::ZERO;
        for basis in 0..self.dimension() {
            let sign = if ((basis as u16 & z_mask).count_ones() & 1) == 0 {
                1.0
            } else {
                -1.0
            };
            let left = self.amplitudes[basis ^ flip_mask].conjugate();
            let term = left.mul(self.amplitudes[basis]).scale(sign);
            sum = sum.add(term);
        }

        // Each overlap bit contributes the conventional Y = iXZ phase.
        let phase = match (x_mask & z_mask).count_ones() & 3 {
            0 => Complex::ONE,
            1 => Complex::I,
            2 => Complex::new(-1.0, 0.0),
            _ => Complex::new(0.0, -1.0),
        };
        let value = phase.mul(sum).scale(1.0 / norm);
        if !finite(value.re) || !finite(value.im) {
            return Err(QreError::NonFiniteAmplitude);
        }
        Ok(value)
    }

    /// Apply Hadamard to `target` (qubit 0 is the least-significant bit).
    pub fn hadamard(&mut self, target: usize) -> Result<(), QreError> {
        self.check_qubit(target)?;
        let bit = 1usize << target;
        let inv_sqrt2 = FRAC_1_SQRT_2;
        let dimension = self.dimension();
        // Preflight every pair so overflow cannot leave a half-transformed state.
        for base in 0..dimension {
            if base & bit == 0 {
                let a = self.amplitudes[base];
                let b = self.amplitudes[base | bit];
                let out0 = a.add(b).scale(inv_sqrt2);
                let out1 = a.sub(b).scale(inv_sqrt2);
                if !finite(out0.re) || !finite(out0.im) || !finite(out1.re) || !finite(out1.im) {
                    return Err(QreError::NonFiniteAmplitude);
                }
            }
        }
        for base in 0..dimension {
            if base & bit == 0 {
                let a = self.amplitudes[base];
                let b = self.amplitudes[base | bit];
                self.amplitudes[base] = a.add(b).scale(inv_sqrt2);
                self.amplitudes[base | bit] = a.sub(b).scale(inv_sqrt2);
            }
        }
        Ok(())
    }

    pub fn pauli_x(&mut self, target: usize) -> Result<(), QreError> {
        self.check_qubit(target)?;
        let bit = 1usize << target;
        for base in 0..self.dimension() {
            if base & bit == 0 {
                self.amplitudes.swap(base, base | bit);
            }
        }
        Ok(())
    }

    pub fn cnot(&mut self, control: usize, target: usize) -> Result<(), QreError> {
        self.check_qubit(control)?;
        self.check_qubit(target)?;
        if control == target {
            return Err(QreError::QubitOutOfRange);
        }
        let control_bit = 1usize << control;
        let target_bit = 1usize << target;
        for index in 0..self.dimension() {
            if index & control_bit != 0 && index & target_bit == 0 {
                self.amplitudes.swap(index, index | target_bit);
            }
        }
        Ok(())
    }

    /// Project onto one computational-basis outcome and renormalize.
    pub fn project_basis(&mut self, index: usize) -> Result<f64, QreError> {
        if index >= self.dimension() {
            return Err(QreError::InvalidBasisIndex);
        }
        let total = self.norm_sqr();
        if !finite(total) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if total <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let raw_weight = self.amplitudes[index].norm_sqr();
        if raw_weight <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let probability = raw_weight / total;
        for i in 0..self.dimension() {
            if i != index {
                self.amplitudes[i] = Complex::ZERO;
            }
        }
        self.amplitudes[index] = self.amplitudes[index].scale(1.0 / sqrt(raw_weight));
        Ok(probability)
    }

    /// Apply a caller-supplied validated single-qubit unitary matrix.
    /// A preflight pass rejects non-finite results before mutating any amplitude.
    pub fn apply_unitary(&mut self, target: usize, unitary: Unitary2) -> Result<(), QreError> {
        self.check_qubit(target)?;
        let bit = 1usize << target;
        let m = unitary.matrix;
        let dimension = self.dimension();
        for base in 0..dimension {
            if base & bit == 0 {
                let a = self.amplitudes[base];
                let b = self.amplitudes[base | bit];
                let out0 = m[0].mul(a).add(m[1].mul(b));
                let out1 = m[2].mul(a).add(m[3].mul(b));
                if !finite(out0.re) || !finite(out0.im) || !finite(out1.re) || !finite(out1.im) {
                    return Err(QreError::NonFiniteAmplitude);
                }
            }
        }
        for base in 0..dimension {
            if base & bit == 0 {
                let a = self.amplitudes[base];
                let b = self.amplitudes[base | bit];
                self.amplitudes[base] = m[0].mul(a).add(m[1].mul(b));
                self.amplitudes[base | bit] = m[2].mul(a).add(m[3].mul(b));
            }
        }
        Ok(())
    }

    /// Sample and collapse the state in the computational basis. The supplied
    /// deterministic RNG is for reproducible simulation, never physical entropy.
    pub fn measure(&mut self, rng: &mut DeterministicRng) -> Result<Measurement, QreError> {
        let outcome = rng.sample(self)?;
        let probability = self.project_basis(outcome)?;
        Ok(Measurement {
            outcome,
            probability,
        })
    }

    fn check_qubit(&self, qubit: usize) -> Result<(), QreError> {
        if qubit >= self.qubits {
            Err(QreError::QubitOutOfRange)
        } else {
            Ok(())
        }
    }
}

/// A validated 2x2 complex unitary matrix, stored in row-major order.
/// The constructor checks both column norms and their complex inner product.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unitary2 {
    matrix: [Complex; 4],
}

impl Unitary2 {
    pub fn new(matrix: [Complex; 4]) -> Result<Self, QreError> {
        for value in matrix {
            if !finite(value.re) || !finite(value.im) {
                return Err(QreError::NonFiniteAmplitude);
            }
        }
        let c0_norm = matrix[0].norm_sqr() + matrix[2].norm_sqr();
        let c1_norm = matrix[1].norm_sqr() + matrix[3].norm_sqr();
        let overlap = matrix[0]
            .conjugate()
            .mul(matrix[1])
            .add(matrix[2].conjugate().mul(matrix[3]));
        if (c0_norm - 1.0).abs() > UNITARY_TOLERANCE
            || (c1_norm - 1.0).abs() > UNITARY_TOLERANCE
            || overlap.norm_sqr() > UNITARY_TOLERANCE * UNITARY_TOLERANCE
        {
            return Err(QreError::InvalidUnitary);
        }
        Ok(Self { matrix })
    }

    pub const fn matrix(&self) -> &[Complex; 4] {
        &self.matrix
    }

    pub const fn identity() -> Self {
        Self {
            matrix: [Complex::ONE, Complex::ZERO, Complex::ZERO, Complex::ONE],
        }
    }

    /// A phase gate with phase i applied to |1>.
    pub const fn phase_i() -> Self {
        Self {
            matrix: [Complex::ONE, Complex::ZERO, Complex::ZERO, Complex::I],
        }
    }
}

/// Fixed-capacity density matrix for reduced-state and mixed-state analysis.
/// Five qubits require 1,024 complex entries (16 KiB); no heap is used.
/// Larger reductions are rejected rather than allocating unbounded storage.
#[derive(Clone)]
pub struct DensityMatrix {
    qubits: usize,
    elements: [Complex; MAX_DENSITY_ELEMENTS],
}

impl DensityMatrix {
    /// Construct rho = |psi><psi| from a finite, nonzero pure state.
    pub fn from_pure(state: &StateVector) -> Result<Self, QreError> {
        if state.qubits() > MAX_DENSITY_QUBITS {
            return Err(QreError::InvalidQubitCount);
        }
        let norm = state.norm_sqr();
        if !finite(norm) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if norm <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let dimension = state.dimension();
        let mut result = Self {
            qubits: state.qubits(),
            elements: [Complex::ZERO; MAX_DENSITY_ELEMENTS],
        };
        for row in 0..dimension {
            for column in 0..dimension {
                result.elements[row * dimension + column] = state.amplitudes[row]
                    .mul(state.amplitudes[column].conjugate())
                    .scale(1.0 / norm);
            }
        }
        Ok(result)
    }

    pub const fn qubits(&self) -> usize {
        self.qubits
    }
    pub const fn dimension(&self) -> usize {
        1usize << self.qubits
    }

    pub fn element(&self, row: usize, column: usize) -> Result<Complex, QreError> {
        if row >= self.dimension() || column >= self.dimension() {
            return Err(QreError::InvalidBasisIndex);
        }
        Ok(self.elements[row * self.dimension() + column])
    }

    /// Trace out every qubit not selected in `keep_mask`. Kept qubits are
    /// compacted in ascending original-qubit order.
    pub fn partial_trace(&self, keep_mask: u16) -> Result<Self, QreError> {
        let valid = (1u16 << self.qubits) - 1;
        if keep_mask & !valid != 0 {
            return Err(QreError::InvalidObservableMask);
        }
        let kept = keep_mask.count_ones() as usize;
        if kept > MAX_DENSITY_QUBITS {
            return Err(QreError::InvalidQubitCount);
        }
        let environment_mask = valid & !keep_mask;
        let out_dim = 1usize << kept;
        let env_dim = 1usize << environment_mask.count_ones();
        let mut result = Self {
            qubits: kept,
            elements: [Complex::ZERO; MAX_DENSITY_ELEMENTS],
        };
        for row in 0..out_dim {
            for column in 0..out_dim {
                let mut sum = Complex::ZERO;
                for environment in 0..env_dim {
                    let full_row =
                        expand_bits(row, keep_mask) | expand_bits(environment, environment_mask);
                    let full_column =
                        expand_bits(column, keep_mask) | expand_bits(environment, environment_mask);
                    sum = sum.add(self.elements[full_row * self.dimension() + full_column]);
                }
                result.elements[row * out_dim + column] = sum;
            }
        }
        Ok(result)
    }

    /// Return Tr(rho^2), a purity of 1 for pure states and below 1 for mixed states.
    pub fn purity(&self) -> Result<f64, QreError> {
        let dimension = self.dimension();
        let mut trace = 0.0;
        for row in 0..dimension {
            for column in 0..dimension {
                let product = self.elements[row * dimension + column]
                    .mul(self.elements[column * dimension + row]);
                trace += product.re;
                if !finite(product.re) || !finite(product.im) {
                    return Err(QreError::NonFiniteAmplitude);
                }
            }
        }
        if !finite(trace) {
            return Err(QreError::NonFiniteAmplitude);
        }
        Ok(trace.clamp(0.0, 1.0))
    }

    /// Linear entropy `1 - Tr(rho^2)`. For a reduced subsystem of a pure
    /// bipartite state this is a simple entanglement indicator; for arbitrary
    /// mixed global states it is not, by itself, an entanglement measure.
    pub fn linear_entropy(&self) -> Result<f64, QreError> {
        Ok((1.0 - self.purity()?).clamp(0.0, 1.0))
    }

    /// Fidelity <psi|rho|psi> for a compatible pure state.
    pub fn fidelity_pure(&self, state: &StateVector) -> Result<f64, QreError> {
        if state.qubits() != self.qubits {
            return Err(QreError::IncompatibleState);
        }
        let norm = state.norm_sqr();
        if !finite(norm) {
            return Err(QreError::NonFiniteAmplitude);
        }
        if norm <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let dimension = self.dimension();
        let mut value = Complex::ZERO;
        for row in 0..dimension {
            for column in 0..dimension {
                value = value.add(
                    state.amplitudes[row]
                        .conjugate()
                        .mul(self.elements[row * dimension + column])
                        .mul(state.amplitudes[column]),
                );
            }
        }
        let fidelity = value.re / norm;
        if !finite(fidelity) || !finite(value.im) {
            return Err(QreError::NonFiniteAmplitude);
        }
        Ok(fidelity.clamp(0.0, 1.0))
    }
}

fn expand_bits(compact: usize, mask: u16) -> usize {
    let mut expanded = 0usize;
    let mut source_bit = 0usize;
    for target_bit in 0..16 {
        if mask & (1u16 << target_bit) != 0 {
            if compact & (1usize << source_bit) != 0 {
                expanded |= 1usize << target_bit;
            }
            source_bit += 1;
        }
    }
    expanded
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Gate {
    Hadamard(usize),
    PauliX(usize),
    Cnot(usize, usize),
    Unitary(usize, Unitary2),
}

/// Fixed-capacity circuit. Its operation array is embedded in the value and
/// cannot grow or allocate. The per-circuit execution budget is 256 gates.
pub struct Circuit {
    qubits: usize,
    len: usize,
    gates: [Gate; MAX_CIRCUIT_OPS],
}

impl Circuit {
    pub fn new(qubits: usize) -> Result<Self, QreError> {
        if qubits > MAX_QUBITS {
            return Err(QreError::InvalidQubitCount);
        }
        Ok(Self {
            qubits,
            len: 0,
            gates: [Gate::Hadamard(0); MAX_CIRCUIT_OPS],
        })
    }

    pub const fn qubits(&self) -> usize {
        self.qubits
    }
    pub const fn len(&self) -> usize {
        self.len
    }
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn push(&mut self, gate: Gate) -> Result<(), QreError> {
        if self.len == MAX_CIRCUIT_OPS {
            return Err(QreError::CircuitFull);
        }
        self.gates[self.len] = gate;
        self.len += 1;
        Ok(())
    }

    pub fn push_hadamard(&mut self, target: usize) -> Result<(), QreError> {
        self.check_qubit(target)?;
        self.push(Gate::Hadamard(target))
    }

    pub fn push_pauli_x(&mut self, target: usize) -> Result<(), QreError> {
        self.check_qubit(target)?;
        self.push(Gate::PauliX(target))
    }

    pub fn push_cnot(&mut self, control: usize, target: usize) -> Result<(), QreError> {
        self.check_qubit(control)?;
        self.check_qubit(target)?;
        if control == target {
            return Err(QreError::QubitOutOfRange);
        }
        self.push(Gate::Cnot(control, target))
    }

    pub fn push_unitary(&mut self, target: usize, unitary: Unitary2) -> Result<(), QreError> {
        self.check_qubit(target)?;
        self.push(Gate::Unitary(target, unitary))
    }

    /// Execute in insertion order. State/circuit dimension mismatch is rejected
    /// before the first operation, so that failure cannot partially run a circuit.
    pub fn execute(&self, state: &mut StateVector) -> Result<(), QreError> {
        if state.qubits() != self.qubits {
            return Err(QreError::InvalidQubitCount);
        }
        for gate in &self.gates[..self.len] {
            match *gate {
                Gate::Hadamard(target) => state.hadamard(target)?,
                Gate::PauliX(target) => state.pauli_x(target)?,
                Gate::Cnot(control, target) => state.cnot(control, target)?,
                Gate::Unitary(target, unitary) => state.apply_unitary(target, unitary)?,
            }
        }
        Ok(())
    }

    fn check_qubit(&self, qubit: usize) -> Result<(), QreError> {
        if qubit >= self.qubits {
            Err(QreError::QubitOutOfRange)
        } else {
            Ok(())
        }
    }
}

/// Result of a simulated computational-basis measurement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measurement {
    pub outcome: usize,
    pub probability: f64,
}

/// A two-boundary experiment: prepare `initial`, evolve by U1, project onto
/// an intermediate basis outcome, evolve by U2, and post-select `final_basis`.
/// `conditional_probability` evaluates P(intermediate | initial, final) using
/// the normalized squared ABL amplitudes for this sequence of projectors.
pub struct TwoBoundaryExperiment {
    initial: StateVector,
    final_basis: usize,
}

impl TwoBoundaryExperiment {
    pub fn new(initial: StateVector, final_basis: usize) -> Result<Self, QreError> {
        if final_basis >= initial.dimension() {
            return Err(QreError::InvalidBasisIndex);
        }
        Ok(Self {
            initial,
            final_basis,
        })
    }

    /// Return P(m | i,f) for an intermediate computational-basis outcome m.
    /// The caller supplies independently computed unitary-evolved states:
    /// `before_measurement = U1|i>` and `backward_final = U2†|f>`.
    /// For basis projectors, the unnormalized weight is
    /// |<f|U2|m><m|U1|i>|² = |backward_final[m]|² |before[m]|².
    pub fn conditional_probability(
        &self,
        before_measurement: &StateVector,
        backward_final: &StateVector,
        outcome: usize,
    ) -> Result<f64, QreError> {
        self.check_compatible(before_measurement)?;
        self.check_compatible(backward_final)?;
        if outcome >= self.initial.dimension() {
            return Err(QreError::InvalidBasisIndex);
        }
        let mut total = 0.0;
        let mut selected = 0.0;
        for index in 0..self.initial.dimension() {
            let weight = before_measurement.amplitudes[index].norm_sqr()
                * backward_final.amplitudes[index].norm_sqr();
            total += weight;
            if index == outcome {
                selected = weight;
            }
        }
        if !finite(total) || total <= EPSILON {
            return Err(QreError::ZeroPostSelectionProbability);
        }
        Ok(selected / total)
    }

    /// Probability of the final boundary under a supplied forward-evolved state.
    pub fn final_boundary_probability(&self, evolved: &StateVector) -> Result<f64, QreError> {
        self.check_compatible(evolved)?;
        evolved.probability(self.final_basis)
    }

    pub fn initial(&self) -> &StateVector {
        &self.initial
    }

    fn check_compatible(&self, state: &StateVector) -> Result<(), QreError> {
        if state.qubits != self.initial.qubits {
            Err(QreError::InvalidQubitCount)
        } else {
            Ok(())
        }
    }
}

/// Small deterministic xorshift64* generator for reproducible sampling.
/// This is a simulation PRNG, not a cryptographic random source.
pub struct DeterministicRng {
    state: u64,
}

impl DeterministicRng {
    pub const fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 {
                0x9e37_79b9_7f4a_7c15
            } else {
                seed
            },
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
    pub fn unit_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / 9_007_199_254_740_992.0)
    }

    pub fn sample(&mut self, state: &StateVector) -> Result<usize, QreError> {
        let norm = state.norm_sqr();
        if !finite(norm) || norm <= EPSILON {
            return Err(QreError::ZeroNorm);
        }
        let needle = self.unit_f64() * norm;
        let mut cumulative = 0.0;
        for (index, amplitude) in state.amplitudes().iter().enumerate() {
            cumulative += amplitude.norm_sqr();
            if needle < cumulative {
                return Ok(index);
            }
        }
        Ok(state.dimension() - 1)
    }
}

/// Fixed-size computational-basis shot histogram. It embeds all 1,024
/// possible outcome counters and never allocates; `shots` is capped so a
/// caller-controlled simulation job has a predictable upper bound.
pub struct ShotHistogram {
    qubits: usize,
    shots: u32,
    counts: [u32; MAX_AMPLITUDES],
}

impl ShotHistogram {
    pub const fn shots(&self) -> u32 {
        self.shots
    }
    pub const fn qubits(&self) -> usize {
        self.qubits
    }

    pub fn count(&self, basis: usize) -> Result<u32, QreError> {
        if basis >= (1usize << self.qubits) {
            return Err(QreError::InvalidBasisIndex);
        }
        Ok(self.counts[basis])
    }

    pub fn frequency(&self, basis: usize) -> Result<f64, QreError> {
        let count = self.count(basis)?;
        if self.shots == 0 {
            return Err(QreError::InvalidShotCount);
        }
        Ok(count as f64 / self.shots as f64)
    }
}

/// Run a bounded number of independent simulated measurements and aggregate
/// their computational-basis outcomes. The RNG is deterministic simulation
/// state, not a cryptographic source or physical quantum randomness.
pub fn run_shots(
    state: &StateVector,
    shots: u32,
    rng: &mut DeterministicRng,
) -> Result<ShotHistogram, QreError> {
    if shots == 0 || shots > MAX_SHOTS {
        return Err(QreError::InvalidShotCount);
    }
    let norm = state.norm_sqr();
    if !finite(norm) {
        return Err(QreError::NonFiniteAmplitude);
    }
    if norm <= EPSILON {
        return Err(QreError::ZeroNorm);
    }
    let mut histogram = ShotHistogram {
        qubits: state.qubits(),
        shots: 0,
        counts: [0; MAX_AMPLITUDES],
    };
    for _ in 0..shots {
        let outcome = rng.sample(state)?;
        histogram.counts[outcome] = histogram.counts[outcome]
            .checked_add(1)
            .ok_or(QreError::InvalidShotCount)?;
        histogram.shots += 1;
    }
    Ok(histogram)
}

const fn finite(value: f64) -> bool {
    value == value && value <= f64::MAX && value >= -f64::MAX
}

// Bit-seeded Newton iteration keeps this crate dependency-free and
// no_std-compatible. Callers reject values <= EPSILON and non-finite inputs.
fn sqrt(value: f64) -> f64 {
    if value <= 0.0 {
        return 0.0;
    }

    // A close exponent-based initial estimate for positive finite IEEE-754 f64.
    // The QRE normalization/projection paths only call this above EPSILON,
    // avoiding subnormal inputs and keeping the quotient well-conditioned.
    let bits = value.to_bits();
    let estimate_bits = (bits >> 1).wrapping_add(0x1ff8_0000_0000_0000);
    let mut estimate = f64::from_bits(estimate_bits);

    // Eight iterations converge to full f64 precision from this seed over the
    // supported positive finite range.
    let mut iteration = 0;
    while iteration < 8 {
        estimate = 0.5 * (estimate + value / estimate);
        iteration += 1;
    }
    estimate
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1.0e-10, "{a} != {b}");
    }

    #[test]
    fn bell_state_is_normalized_and_correlated() {
        let mut state = StateVector::zero(2).unwrap();
        state.hadamard(0).unwrap();
        state.cnot(0, 1).unwrap();
        close(state.norm_sqr(), 1.0);
        close(state.probability(0).unwrap(), 0.5);
        close(state.probability(3).unwrap(), 0.5);
        close(state.probability(1).unwrap(), 0.0);
    }

    #[test]
    fn basis_projection_renormalizes() {
        let mut state = StateVector::zero(1).unwrap();
        state.hadamard(0).unwrap();
        close(state.project_basis(1).unwrap(), 0.5);
        close(state.norm_sqr(), 1.0);
        close(state.probability(1).unwrap(), 1.0);
    }

    #[test]
    fn two_boundary_conditioning_is_normalized() {
        let initial = StateVector::basis(1, 0).unwrap();
        let experiment = TwoBoundaryExperiment::new(initial, 0).unwrap();
        let mut forward = StateVector::zero(1).unwrap();
        forward.hadamard(0).unwrap();
        // |f> = |0>; for identity evolution U2, U2†|f> = |0>.
        let backward = StateVector::basis(1, 0).unwrap();
        close(
            experiment
                .conditional_probability(&forward, &backward, 0)
                .unwrap(),
            1.0,
        );
        close(
            experiment
                .conditional_probability(&forward, &backward, 1)
                .unwrap(),
            0.0,
        );
    }

    #[test]
    fn postselection_zero_probability_is_rejected() {
        let initial = StateVector::basis(1, 0).unwrap();
        let experiment = TwoBoundaryExperiment::new(initial, 1).unwrap();
        let forward = StateVector::basis(1, 0).unwrap();
        let backward = StateVector::basis(1, 1).unwrap();
        assert_eq!(
            experiment.conditional_probability(&forward, &backward, 0),
            Err(QreError::ZeroPostSelectionProbability)
        );
    }

    #[test]
    fn size_and_index_limits_are_enforced() {
        assert!(matches!(
            StateVector::zero(MAX_QUBITS + 1),
            Err(QreError::InvalidQubitCount)
        ));
        assert!(matches!(
            StateVector::basis(2, 4),
            Err(QreError::InvalidBasisIndex)
        ));
    }

    #[test]
    fn no_std_square_root_handles_normalization_range() {
        close(sqrt(1.0e-12), 1.0e-6);
        close(sqrt(0.25), 0.5);
        close(sqrt(0.5), core::f64::consts::FRAC_1_SQRT_2);
        close(sqrt(2.0), core::f64::consts::SQRT_2);
        close(sqrt(1.0e6), 1.0e3);
        assert_eq!(sqrt(0.0), 0.0);
        assert_eq!(sqrt(-1.0), 0.0);
    }

    #[test]
    fn deterministic_sampling_repeats_for_same_seed() {
        let mut state = StateVector::zero(1).unwrap();
        state.hadamard(0).unwrap();
        let mut a = DeterministicRng::new(42);
        let mut b = DeterministicRng::new(42);
        for _ in 0..32 {
            assert_eq!(a.sample(&state).unwrap(), b.sample(&state).unwrap());
        }
    }

    #[test]
    fn validated_phase_unitary_preserves_norm_and_changes_phase() {
        let mut state = StateVector::zero(1).unwrap();
        state.hadamard(0).unwrap();
        state.apply_unitary(0, Unitary2::phase_i()).unwrap();
        close(state.norm_sqr(), 1.0);
        close(state.amplitudes()[0].re, core::f64::consts::FRAC_1_SQRT_2);
        close(state.amplitudes()[1].im, core::f64::consts::FRAC_1_SQRT_2);
        assert_eq!(
            Unitary2::new([Complex::ONE, Complex::ONE, Complex::ZERO, Complex::ONE]),
            Err(QreError::InvalidUnitary)
        );

        let h = core::f64::consts::FRAC_1_SQRT_2;
        let matrix_h = Unitary2::new([
            Complex::new(h, 0.0),
            Complex::new(h, 0.0),
            Complex::new(h, 0.0),
            Complex::new(-h, 0.0),
        ])
        .unwrap();
        let mut basis = StateVector::zero(1).unwrap();
        basis.apply_unitary(0, matrix_h).unwrap();
        close(basis.probability(0).unwrap(), 0.5);
        close(basis.probability(1).unwrap(), 0.5);
    }

    #[test]
    fn circuit_executor_matches_manual_gate_sequence() {
        let mut circuit = Circuit::new(2).unwrap();
        circuit.push_hadamard(0).unwrap();
        circuit.push_cnot(0, 1).unwrap();
        circuit.push_unitary(1, Unitary2::phase_i()).unwrap();
        let mut via_circuit = StateVector::zero(2).unwrap();
        let mut manual = StateVector::zero(2).unwrap();
        circuit.execute(&mut via_circuit).unwrap();
        manual.hadamard(0).unwrap();
        manual.cnot(0, 1).unwrap();
        manual.apply_unitary(1, Unitary2::phase_i()).unwrap();
        assert_eq!(via_circuit.amplitudes(), manual.amplitudes());
        close(via_circuit.norm_sqr(), 1.0);
    }

    #[test]
    fn circuit_rejects_capacity_and_dimension_mismatch() {
        let mut circuit = Circuit::new(1).unwrap();
        for _ in 0..MAX_CIRCUIT_OPS {
            circuit.push_hadamard(0).unwrap();
        }
        assert_eq!(circuit.push_pauli_x(0), Err(QreError::CircuitFull));
        let mut wrong_state = StateVector::zero(2).unwrap();
        assert_eq!(
            circuit.execute(&mut wrong_state),
            Err(QreError::InvalidQubitCount)
        );
        assert_eq!(
            Circuit::new(MAX_QUBITS + 1).err(),
            Some(QreError::InvalidQubitCount)
        );
    }

    #[test]
    fn measurement_collapses_to_sampled_basis_state() {
        let mut state = StateVector::zero(2).unwrap();
        state.hadamard(0).unwrap();
        state.hadamard(1).unwrap();
        let mut rng = DeterministicRng::new(0xAE12_D033);
        let result = state.measure(&mut rng).unwrap();
        close(result.probability, 0.25);
        close(state.norm_sqr(), 1.0);
        close(state.probability(result.outcome).unwrap(), 1.0);
        for index in 0..state.dimension() {
            if index != result.outcome {
                close(state.probability(index).unwrap(), 0.0);
            }
        }
    }

    #[test]
    fn circuit_rejects_invalid_target_before_execution() {
        let mut circuit = Circuit::new(1).unwrap();
        assert_eq!(circuit.push_hadamard(1), Err(QreError::QubitOutOfRange));
        assert_eq!(circuit.push_cnot(0, 0), Err(QreError::QubitOutOfRange));
        assert!(circuit.is_empty());
    }

    #[test]
    fn born_probabilities_are_normalized_for_scaled_states() {
        let mut state = StateVector::zero(1).unwrap();
        state.set_amplitude(0, Complex::new(3.0, 0.0)).unwrap();
        state.set_amplitude(1, Complex::new(4.0, 0.0)).unwrap();
        close(state.probability(0).unwrap(), 0.36);
        close(state.probability(1).unwrap(), 0.64);
        close(state.expectation_pauli_z(1).unwrap(), -0.28);
        close(state.project_basis(1).unwrap(), 0.64);
        close(state.norm_sqr(), 1.0);
    }

    #[test]
    fn hadamard_overflow_is_rejected_without_partial_mutation() {
        let mut state = StateVector::zero(1).unwrap();
        state.set_amplitude(0, Complex::new(f64::MAX, 0.0)).unwrap();
        state.set_amplitude(1, Complex::new(f64::MAX, 0.0)).unwrap();
        let before0 = state.amplitudes()[0];
        let before1 = state.amplitudes()[1];
        assert_eq!(state.hadamard(0), Err(QreError::NonFiniteAmplitude));
        assert_eq!(state.amplitudes()[0], before0);
        assert_eq!(state.amplitudes()[1], before1);
    }

    #[test]
    fn pauli_z_expectations_match_bell_correlations() {
        let mut bell = StateVector::zero(2).unwrap();
        bell.hadamard(0).unwrap();
        bell.cnot(0, 1).unwrap();
        close(bell.expectation_pauli_z(0b01).unwrap(), 0.0);
        close(bell.expectation_pauli_z(0b10).unwrap(), 0.0);
        close(bell.expectation_pauli_z(0b11).unwrap(), 1.0);
        close(bell.expectation_pauli_z(0).unwrap(), 1.0);
    }

    #[test]
    fn pauli_z_rejects_out_of_range_observable_bits() {
        let state = StateVector::zero(1).unwrap();
        assert_eq!(
            state.expectation_pauli_z(0b10),
            Err(QreError::InvalidObservableMask)
        );
    }

    #[test]
    fn bounded_shot_histogram_counts_all_samples() {
        let mut state = StateVector::zero(2).unwrap();
        state.hadamard(0).unwrap();
        state.cnot(0, 1).unwrap();
        let mut rng = DeterministicRng::new(0xD34);
        let histogram = run_shots(&state, 1024, &mut rng).unwrap();
        assert_eq!(histogram.shots(), 1024);
        assert_eq!(histogram.qubits(), 2);
        assert_eq!(histogram.count(1).unwrap(), 0);
        assert_eq!(histogram.count(2).unwrap(), 0);
        assert_eq!(
            histogram.count(0).unwrap() + histogram.count(3).unwrap(),
            1024
        );
        close(
            histogram.frequency(0).unwrap() + histogram.frequency(3).unwrap(),
            1.0,
        );
    }

    #[test]
    fn shot_budget_is_enforced() {
        let state = StateVector::zero(1).unwrap();
        let mut rng = DeterministicRng::new(7);
        assert_eq!(
            run_shots(&state, 0, &mut rng).err(),
            Some(QreError::InvalidShotCount)
        );
        assert_eq!(
            run_shots(&state, MAX_SHOTS + 1, &mut rng).err(),
            Some(QreError::InvalidShotCount)
        );
    }

    #[test]
    fn maximum_qubit_and_shot_budget_conserve_histogram() {
        let state = StateVector::basis(MAX_QUBITS, MAX_AMPLITUDES - 1).unwrap();
        let mut rng = DeterministicRng::new(0xD35);
        let histogram = run_shots(&state, MAX_SHOTS, &mut rng).unwrap();
        assert_eq!(histogram.qubits(), MAX_QUBITS);
        assert_eq!(histogram.shots(), MAX_SHOTS);
        let mut total = 0u32;
        for basis in 0..MAX_AMPLITUDES {
            total += histogram.count(basis).unwrap();
        }
        assert_eq!(total, MAX_SHOTS);
        assert_eq!(histogram.count(MAX_AMPLITUDES - 1).unwrap(), MAX_SHOTS);
        assert_eq!(histogram.frequency(MAX_AMPLITUDES - 1).unwrap(), 1.0);
        assert_eq!(
            histogram.count(MAX_AMPLITUDES),
            Err(QreError::InvalidBasisIndex)
        );
    }

    #[test]
    fn pauli_z_known_basis_signs_and_identity_are_exact() {
        let state = StateVector::basis(2, 0b10).unwrap();
        close(state.expectation_pauli_z(0).unwrap(), 1.0);
        close(state.expectation_pauli_z(0b01).unwrap(), 1.0);
        close(state.expectation_pauli_z(0b10).unwrap(), -1.0);
        close(state.expectation_pauli_z(0b11).unwrap(), -1.0);
    }

    #[test]
    fn general_pauli_observables_match_single_qubit_eigenstates() {
        let mut plus_x = StateVector::zero(1).unwrap();
        plus_x.hadamard(0).unwrap();
        let x = plus_x.expectation_pauli(1, 0).unwrap();
        close(x.re, 1.0);
        close(x.im, 0.0);
        let y = plus_x.expectation_pauli(1, 1).unwrap();
        close(y.re, 0.0);
        close(y.im, 0.0);

        let mut plus_y = StateVector::zero(1).unwrap();
        plus_y.hadamard(0).unwrap();
        plus_y.apply_unitary(0, Unitary2::phase_i()).unwrap();
        let y = plus_y.expectation_pauli(1, 1).unwrap();
        close(y.re, 1.0);
        close(y.im, 0.0);
        let z = plus_y.expectation_pauli(0, 1).unwrap();
        close(z.re, 0.0);
        close(z.im, 0.0);
    }

    #[test]
    fn general_pauli_observables_match_bell_state_correlations() {
        let mut bell = StateVector::zero(2).unwrap();
        bell.hadamard(0).unwrap();
        bell.cnot(0, 1).unwrap();
        close(bell.expectation_pauli(0b11, 0).unwrap().re, 1.0);
        close(bell.expectation_pauli(0, 0b11).unwrap().re, 1.0);
        close(bell.expectation_pauli(0b11, 0b11).unwrap().re, -1.0);
        close(bell.expectation_pauli(0b11, 0b11).unwrap().im, 0.0);
    }

    #[test]
    fn general_pauli_observables_reject_invalid_masks_and_zero_norm() {
        let state = StateVector::zero(1).unwrap();
        assert_eq!(
            state.expectation_pauli(0b10, 0),
            Err(QreError::InvalidObservableMask)
        );
        assert_eq!(
            state.expectation_pauli(0, 0b10),
            Err(QreError::InvalidObservableMask)
        );
        let zero = StateVector {
            qubits: 1,
            amplitudes: [Complex::ZERO; MAX_AMPLITUDES],
        };
        assert_eq!(zero.expectation_pauli(1, 0), Err(QreError::ZeroNorm));
    }

    #[test]
    fn unitary_constructor_rejects_non_finite_matrix_entries() {
        assert_eq!(
            Unitary2::new([
                Complex::ONE,
                Complex::ZERO,
                Complex::ZERO,
                Complex::new(f64::NAN, 0.0)
            ]),
            Err(QreError::NonFiniteAmplitude),
        );
        assert_eq!(
            Unitary2::new([
                Complex::ONE,
                Complex::ZERO,
                Complex::ZERO,
                Complex::new(f64::INFINITY, 0.0)
            ]),
            Err(QreError::NonFiniteAmplitude),
        );
    }

    #[test]
    fn phase_unitary_preserves_norm_for_complex_superposition() {
        let mut state = StateVector::zero(2).unwrap();
        state.set_amplitude(0, Complex::new(0.5, 0.5)).unwrap();
        state.set_amplitude(1, Complex::new(-0.5, 0.5)).unwrap();
        state.set_amplitude(2, Complex::new(0.5, -0.5)).unwrap();
        state.set_amplitude(3, Complex::new(-0.5, -0.5)).unwrap();
        let before = state.norm_sqr();
        state.apply_unitary(1, Unitary2::phase_i()).unwrap();
        close(state.norm_sqr(), before);
    }

    #[test]
    fn two_boundary_conditional_probability_is_scale_invariant() {
        let initial = StateVector::basis(1, 0).unwrap();
        let experiment = TwoBoundaryExperiment::new(initial, 0).unwrap();
        let mut forward = StateVector::zero(1).unwrap();
        forward.hadamard(0).unwrap();
        let mut backward = StateVector::zero(1).unwrap();
        backward.hadamard(0).unwrap();
        let baseline = experiment
            .conditional_probability(&forward, &backward, 0)
            .unwrap();
        for amplitude in backward.amplitudes.iter_mut() {
            *amplitude = amplitude.scale(7.0);
        }
        close(
            experiment
                .conditional_probability(&forward, &backward, 0)
                .unwrap(),
            baseline,
        );
        close(baseline, 0.5);
    }

    #[test]
    fn maximum_shot_budget_on_ten_qubit_state_conserves_all_counts() {
        let mut state = StateVector::zero(MAX_QUBITS).unwrap();
        for qubit in 0..MAX_QUBITS {
            state.hadamard(qubit).unwrap();
        }
        let mut rng = DeterministicRng::new(0xD35_2026);
        let histogram = run_shots(&state, MAX_SHOTS, &mut rng).unwrap();
        let mut total = 0u32;
        for basis in 0..MAX_AMPLITUDES {
            total += histogram.count(basis).unwrap();
        }
        assert_eq!(total, MAX_SHOTS);
        assert_eq!(histogram.shots(), MAX_SHOTS);
    }

    #[test]
    fn invalid_shot_budget_does_not_advance_rng() {
        let state = StateVector::zero(1).unwrap();
        let mut actual = DeterministicRng::new(0xD35_4096);
        let mut control = DeterministicRng::new(0xD35_4096);
        assert_eq!(
            run_shots(&state, 0, &mut actual).err(),
            Some(QreError::InvalidShotCount)
        );
        assert_eq!(
            run_shots(&state, MAX_SHOTS + 1, &mut actual).err(),
            Some(QreError::InvalidShotCount)
        );
        assert_eq!(actual.next_u64(), control.next_u64());
    }

    #[test]
    fn zero_norm_shot_run_is_rejected_without_consuming_rng() {
        let mut state = StateVector::zero(1).unwrap();
        state.set_amplitude(0, Complex::ZERO).unwrap();
        let mut actual = DeterministicRng::new(0xD350);
        let mut control = DeterministicRng::new(0xD350);
        assert_eq!(
            run_shots(&state, 1, &mut actual).err(),
            Some(QreError::ZeroNorm)
        );
        assert_eq!(actual.next_u64(), control.next_u64());
    }

    #[test]
    fn state_fidelity_is_phase_and_scale_invariant() {
        let mut a = StateVector::zero(1).unwrap();
        a.hadamard(0).unwrap();
        let mut b = a.clone();
        let scaled_zero = Complex::I.mul(b.amplitudes()[0]).scale(7.0);
        let scaled_one = Complex::I.mul(b.amplitudes()[1]).scale(7.0);
        b.set_amplitude(0, scaled_zero).unwrap();
        b.set_amplitude(1, scaled_one).unwrap();
        close(a.fidelity(&a).unwrap(), 1.0);
        close(a.fidelity(&b).unwrap(), 1.0);
        let orthogonal = StateVector::basis(1, 1).unwrap();
        close(
            StateVector::basis(1, 0)
                .unwrap()
                .fidelity(&orthogonal)
                .unwrap(),
            0.0,
        );
        assert_eq!(
            a.fidelity(&StateVector::zero(2).unwrap()),
            Err(QreError::IncompatibleState)
        );
    }

    #[test]
    fn density_matrix_from_pure_state_has_unit_purity_and_fidelity() {
        let mut state = StateVector::zero(2).unwrap();
        state.hadamard(0).unwrap();
        state.cnot(0, 1).unwrap();
        let density = DensityMatrix::from_pure(&state).unwrap();
        close(density.purity().unwrap(), 1.0);
        close(density.linear_entropy().unwrap(), 0.0);
        close(density.fidelity_pure(&state).unwrap(), 1.0);
        close(density.element(0, 3).unwrap().re, 0.5);
        close(density.element(0, 3).unwrap().im, 0.0);
    }

    #[test]
    fn bell_partial_trace_produces_maximally_mixed_reduced_state() {
        let mut bell = StateVector::zero(2).unwrap();
        bell.hadamard(0).unwrap();
        bell.cnot(0, 1).unwrap();
        let density = DensityMatrix::from_pure(&bell).unwrap();
        let reduced = density.partial_trace(0b01).unwrap();
        assert_eq!(reduced.qubits(), 1);
        close(reduced.element(0, 0).unwrap().re, 0.5);
        close(reduced.element(1, 1).unwrap().re, 0.5);
        close(reduced.element(0, 1).unwrap().norm_sqr(), 0.0);
        close(reduced.purity().unwrap(), 0.5);
        close(reduced.linear_entropy().unwrap(), 0.5);
        let zero = StateVector::basis(1, 0).unwrap();
        close(reduced.fidelity_pure(&zero).unwrap(), 0.5);
    }

    #[test]
    fn density_matrix_partial_trace_validates_masks_and_capacity() {
        let state = StateVector::zero(2).unwrap();
        let density = DensityMatrix::from_pure(&state).unwrap();
        assert_eq!(
            density.partial_trace(0b100).err(),
            Some(QreError::InvalidObservableMask)
        );
        assert_eq!(density.element(4, 0), Err(QreError::InvalidBasisIndex));
        assert_eq!(
            DensityMatrix::from_pure(&StateVector::zero(MAX_DENSITY_QUBITS + 1).unwrap()).err(),
            Some(QreError::InvalidQubitCount)
        );
        let zero = StateVector::zero(1).unwrap();
        let mut invalid = zero.clone();
        invalid.set_amplitude(0, Complex::ZERO).unwrap();
        assert_eq!(
            DensityMatrix::from_pure(&invalid).err(),
            Some(QreError::ZeroNorm)
        );
    }
}
