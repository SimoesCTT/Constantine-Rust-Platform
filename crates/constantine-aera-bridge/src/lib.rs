#![no_std]
//! Scalar envelope codec for a Constantine user-space service communicating over
//! AERA's capability-protected IPC message arguments. This is not a syscall
//! implementation; target ABI linkage and bulk-payload transport require review.

pub const ENVELOPE_MAGIC: u16 = 0x4354; // "CT"
pub const ENVELOPE_VERSION: u8 = 1;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum IpcTypeCode {
    Notify = 1,
    Request = 2,
    Response = 3,
    DeviceIo = 4,
}

impl IpcTypeCode {
    pub const fn from_raw(value: u64) -> Result<Self, BridgeError> {
        match value {
            1 => Ok(Self::Notify),
            2 => Ok(Self::Request),
            3 => Ok(Self::Response),
            4 => Ok(Self::DeviceIo),
            _ => Err(BridgeError::InvalidIpcType),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum BridgeOpcode {
    Ping = 1,
    GetHealth = 2,
    SubmitSetpoint = 3,
    EmergencyStop = 4,
    TelemetryReady = 5,
    DeviceCommand = 6,
}

impl BridgeOpcode {
    pub const fn from_raw(value: u8) -> Result<Self, BridgeError> {
        match value {
            1 => Ok(Self::Ping),
            2 => Ok(Self::GetHealth),
            3 => Ok(Self::SubmitSetpoint),
            4 => Ok(Self::EmergencyStop),
            5 => Ok(Self::TelemetryReady),
            6 => Ok(Self::DeviceCommand),
            _ => Err(BridgeError::InvalidOpcode),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BridgeError {
    InvalidIpcType,
    InvalidSenderPid,
    UnauthorizedSender,
    InvalidIpcTypeForOpcode,
    InvalidMagic,
    InvalidVersion,
    InvalidOpcode,
    InvalidReservedBits,
}

/// Payload words from the kernel-received IPC record. Native direct SendIpc
/// supplies arg0 and arg1 payload words; the third receive word is zero for
/// that syscall. This is not a memory-layout ABI struct.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct IpcArgs {
    pub message_type: IpcTypeCode,
    pub arg0: u64,
    pub arg1: u64,
    pub arg2: u64,
}

const fn pair_is_valid(message_type: IpcTypeCode, opcode: BridgeOpcode) -> bool {
    match opcode {
        BridgeOpcode::Ping | BridgeOpcode::GetHealth | BridgeOpcode::SubmitSetpoint => {
            matches!(message_type, IpcTypeCode::Request | IpcTypeCode::Response)
        }
        BridgeOpcode::EmergencyStop | BridgeOpcode::TelemetryReady => {
            matches!(message_type, IpcTypeCode::Notify)
        }
        BridgeOpcode::DeviceCommand => matches!(message_type, IpcTypeCode::DeviceIo),
    }
}

/// Local mirror of the AERA IPC receive fields inspected in the supplied
/// kernel source. It intentionally has no `repr(C)` ABI claim.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ReceivedIpcMessage {
    pub sender_pid: u64,
    pub args: IpcArgs,
}

impl ReceivedIpcMessage {
    /// Decode only after preserving the kernel-stamped sender identity for the
    /// service's authorization policy.
    pub const fn decode_envelope(self) -> Result<BridgeEnvelope, BridgeError> {
        if self.sender_pid == 0 {
            return Err(BridgeError::InvalidSenderPid);
        }
        BridgeEnvelope::decode(self.args)
    }

    /// Decode only when the kernel-stamped sender matches the service's
    /// currently authorized peer PID. Capability checks remain kernel-owned.
    pub const fn decode_for_sender(
        self,
        expected_sender_pid: u64,
    ) -> Result<BridgeEnvelope, BridgeError> {
        if self.sender_pid == 0 || expected_sender_pid == 0 {
            return Err(BridgeError::InvalidSenderPid);
        }
        if self.sender_pid != expected_sender_pid {
            return Err(BridgeError::UnauthorizedSender);
        }
        BridgeEnvelope::decode(self.args)
    }
}

/// Constantine envelope packs magic/version/opcode/correlation into the first
/// payload word and carries one opaque scalar in the second. Typed setpoints
/// use a bounded seven-message fragmentation protocol over the same two words.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BridgeEnvelope {
    pub message_type: IpcTypeCode,
    pub opcode: BridgeOpcode,
    pub correlation_id: u32,
    pub scalar: u64,
}

impl BridgeEnvelope {
    /// Encode to the two scalar payload words accepted by AERA's native
    /// SendIpc syscall. Header layout: magic[63:48], version[47:40],
    /// opcode[39:32], correlation_id[31:0]; arg1 is the opaque scalar and
    /// arg2 remains zero because direct SendIpc does not transmit a third word.
    pub fn encode(self) -> Result<IpcArgs, BridgeError> {
        if !pair_is_valid(self.message_type, self.opcode) {
            return Err(BridgeError::InvalidIpcTypeForOpcode);
        }
        let header = ((ENVELOPE_MAGIC as u64) << 48)
            | ((ENVELOPE_VERSION as u64) << 40)
            | ((self.opcode as u64) << 32)
            | (self.correlation_id as u64);
        Ok(IpcArgs {
            message_type: self.message_type,
            arg0: header,
            arg1: self.scalar,
            arg2: 0,
        })
    }

    pub const fn decode(args: IpcArgs) -> Result<Self, BridgeError> {
        if args.arg2 != 0 {
            return Err(BridgeError::InvalidReservedBits);
        }
        let magic = (args.arg0 >> 48) as u16;
        if magic != ENVELOPE_MAGIC {
            return Err(BridgeError::InvalidMagic);
        }
        let version = ((args.arg0 >> 40) & 0xFF) as u8;
        if version != ENVELOPE_VERSION {
            return Err(BridgeError::InvalidVersion);
        }
        let opcode_raw = ((args.arg0 >> 32) & 0xFF) as u8;
        let opcode = match BridgeOpcode::from_raw(opcode_raw) {
            Ok(op) => op,
            Err(e) => return Err(e),
        };
        let correlation_id = args.arg0 as u32;
        if !pair_is_valid(args.message_type, opcode) {
            return Err(BridgeError::InvalidIpcTypeForOpcode);
        }
        Ok(Self {
            message_type: args.message_type,
            opcode,
            correlation_id,
            scalar: args.arg1,
        })
    }
}

/// Generic capability-rights bitmask helper. It does not define AERA's actual
/// CapRights bit assignments; those must be imported from the target ABI.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RightsMask(u64);

impl RightsMask {
    pub const fn new(bits: u64) -> Self {
        Self(bits)
    }
    pub const fn bits(self) -> u64 {
        self.0
    }
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Return the requested rights only when they are a nonempty subset of the
    /// parent's rights. Kernel GRANT authority is checked separately by AERA.
    pub const fn attenuate(parent: Self, requested: Self) -> Result<Self, RightsError> {
        if requested.is_empty() {
            return Err(RightsError::EmptyRights);
        }
        if (requested.0 & !parent.0) != 0 {
            return Err(RightsError::RightsAmplification);
        }
        Ok(requested)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RightsError {
    EmptyRights,
    RightsAmplification,
}

/// Source-grounded capacity of the inspected AERA IPC endpoint FIFO.
pub const AERA_ENDPOINT_CAPACITY: usize = 16;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QueueError {
    ZeroCapacity,
    Full,
}

/// Fixed-capacity mock endpoint queue for bridge backpressure tests. It models
/// the FIFO storage behavior only; it does not model capabilities or wakeups.
pub struct MockEndpointQueue<const N: usize> {
    slots: [Option<ReceivedIpcMessage>; N],
    head: usize,
    len: usize,
}

impl<const N: usize> MockEndpointQueue<N> {
    pub const fn new() -> Self {
        Self {
            slots: [None; N],
            head: 0,
            len: 0,
        }
    }
    pub const fn capacity(&self) -> usize {
        N
    }
    pub const fn len(&self) -> usize {
        self.len
    }
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub const fn is_full(&self) -> bool {
        N == 0 || self.len == N
    }

    pub fn push(&mut self, message: ReceivedIpcMessage) -> Result<(), QueueError> {
        if N == 0 {
            return Err(QueueError::ZeroCapacity);
        }
        if self.len == N {
            return Err(QueueError::Full);
        }
        let tail = (self.head + self.len) % N;
        self.slots[tail] = Some(message);
        self.len += 1;
        Ok(())
    }

    pub fn pop(&mut self) -> Option<ReceivedIpcMessage> {
        if self.len == 0 || N == 0 {
            return None;
        }
        let message = self.slots[self.head].take()?;
        self.head = (self.head + 1) % N;
        self.len -= 1;
        Some(message)
    }
}

impl<const N: usize> Default for MockEndpointQueue<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Versioned, explicitly serialized control-setpoint payload. This payload is
/// intended for transport in bounded IPC fragments. It is not packed into a
/// single message. All multi-byte values
/// are little-endian IEEE-754/u64. Reserved bytes must remain zero.
pub const SETPOINT_WIRE_VERSION: u8 = 1;
pub const SETPOINT_WIRE_LEN: usize = 44;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SetpointWire {
    pub timestamp_ns: u64,
    pub mode: constantine_types::ControlMode,
    pub position_m: constantine_types::Vec3,
    pub velocity_m_s: constantine_types::Vec3,
    pub yaw_rad: f32,
    pub yaw_rate_rad_s: f32,
}

impl SetpointWire {
    pub const fn from_setpoint(value: constantine_types::ControlSetpoint) -> Self {
        Self {
            timestamp_ns: value.timestamp.0,
            mode: value.mode,
            position_m: value.position_m,
            velocity_m_s: value.velocity_m_s,
            yaw_rad: value.yaw_rad,
            yaw_rate_rad_s: value.yaw_rate_rad_s,
        }
    }

    pub const fn to_setpoint(self) -> constantine_types::ControlSetpoint {
        constantine_types::ControlSetpoint {
            timestamp: constantine_types::TimestampNs(self.timestamp_ns),
            mode: self.mode,
            position_m: self.position_m,
            velocity_m_s: self.velocity_m_s,
            yaw_rad: self.yaw_rad,
            yaw_rate_rad_s: self.yaw_rate_rad_s,
        }
    }

    pub fn encode(self) -> Result<[u8; SETPOINT_WIRE_LEN], TypedPayloadError> {
        if !self.position_m.is_finite()
            || !self.velocity_m_s.is_finite()
            || !self.yaw_rad.is_finite()
            || !self.yaw_rate_rad_s.is_finite()
        {
            return Err(TypedPayloadError::NonFiniteValue);
        }
        let mut out = [0_u8; SETPOINT_WIRE_LEN];
        out[0..8].copy_from_slice(&self.timestamp_ns.to_le_bytes());
        out[8] = match self.mode {
            constantine_types::ControlMode::Disarmed => 0,
            constantine_types::ControlMode::Position => 1,
            constantine_types::ControlMode::Velocity => 2,
            constantine_types::ControlMode::Attitude => 3,
            constantine_types::ControlMode::EmergencyStop => 4,
        };
        out[9] = SETPOINT_WIRE_VERSION;
        // out[10..12] reserved and zeroed.
        let values = [
            self.position_m.x,
            self.position_m.y,
            self.position_m.z,
            self.velocity_m_s.x,
            self.velocity_m_s.y,
            self.velocity_m_s.z,
            self.yaw_rad,
            self.yaw_rate_rad_s,
        ];
        let mut i = 0;
        while i < values.len() {
            let start = 12 + i * 4;
            out[start..start + 4].copy_from_slice(&values[i].to_bits().to_le_bytes());
            i += 1;
        }
        Ok(out)
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, TypedPayloadError> {
        if bytes.len() != SETPOINT_WIRE_LEN {
            return Err(TypedPayloadError::InvalidLength);
        }
        if bytes[9] != SETPOINT_WIRE_VERSION {
            return Err(TypedPayloadError::UnsupportedVersion);
        }
        if bytes[10] != 0 || bytes[11] != 0 {
            return Err(TypedPayloadError::NonzeroReservedBytes);
        }
        let mode = match bytes[8] {
            0 => constantine_types::ControlMode::Disarmed,
            1 => constantine_types::ControlMode::Position,
            2 => constantine_types::ControlMode::Velocity,
            3 => constantine_types::ControlMode::Attitude,
            4 => constantine_types::ControlMode::EmergencyStop,
            _ => return Err(TypedPayloadError::InvalidControlMode),
        };
        let timestamp_ns = u64::from_le_bytes(
            bytes[0..8]
                .try_into()
                .map_err(|_| TypedPayloadError::InvalidLength)?,
        );
        let mut values = [0_f32; 8];
        let mut i = 0;
        while i < values.len() {
            let start = 12 + i * 4;
            let bits = u32::from_le_bytes(
                bytes[start..start + 4]
                    .try_into()
                    .map_err(|_| TypedPayloadError::InvalidLength)?,
            );
            values[i] = f32::from_bits(bits);
            if !values[i].is_finite() {
                return Err(TypedPayloadError::NonFiniteValue);
            }
            i += 1;
        }
        Ok(Self {
            timestamp_ns,
            mode,
            position_m: constantine_types::Vec3::new(values[0], values[1], values[2]),
            velocity_m_s: constantine_types::Vec3::new(values[3], values[4], values[5]),
            yaw_rad: values[6],
            yaw_rate_rad_s: values[7],
        })
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TypedPayloadError {
    InvalidLength,
    InvalidFragmentCount,
    InvalidFragmentIndex,
    FragmentCorrelationMismatch,
    NonzeroFragmentPadding,
    InvalidFragmentEnvelope,
    UnsupportedVersion,
    InvalidControlMode,
    NonzeroReservedBytes,
    NonFiniteValue,
}

/// Direct AERA SendIpc transports two scalar payload words. The typed payload
/// is divided into seven ordered messages, each carrying a 7-byte data chunk
/// and an 8-bit fragment index in the second word.
pub const SETPOINT_FRAGMENT_DATA_BYTES: usize = 7;
pub const SETPOINT_FRAGMENT_COUNT: usize =
    (SETPOINT_WIRE_LEN + SETPOINT_FRAGMENT_DATA_BYTES - 1) / SETPOINT_FRAGMENT_DATA_BYTES;

pub trait IpcTransport {
    type Error;
    fn send(
        &mut self,
        endpoint: u64,
        message_type: IpcTypeCode,
        header_word: u64,
        payload_word: u64,
    ) -> Result<(), Self::Error>;
}

#[derive(Debug, PartialEq)]
pub enum SetpointSendError<E> {
    InvalidPayload(TypedPayloadError),
    Transport { fragment_index: u8, error: E },
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FragmentAssemblyError {
    InvalidTimeout,
    InvalidSenderPid,
    InvalidEnvelope,
    InvalidFragmentIndex,
    NonzeroPadding,
    ClockRegression,
    CapacityFull,
    ConflictingDuplicate,
    InvalidPayload(TypedPayloadError),
}

#[derive(Clone, Copy)]
struct FragmentSlot {
    active: bool,
    correlation_id: u32,
    sender_pid: u64,
    last_activity_ns: u64,
    received_mask: u8,
    payload: [u8; SETPOINT_WIRE_LEN],
}

impl FragmentSlot {
    const EMPTY: Self = Self {
        active: false,
        correlation_id: 0,
        sender_pid: 0,
        last_activity_ns: 0,
        received_mask: 0,
        payload: [0; SETPOINT_WIRE_LEN],
    };
}

/// Allocation-free bounded receiver assembler. It supports interleaved
/// sender/correlation groups and explicit caller-driven timeout expiration; callers must
/// invoke `expire`/`push` using one monotonic clock and a nonzero timeout.
pub struct SetpointFragmentAssembler<const SLOTS: usize> {
    slots: [FragmentSlot; SLOTS],
    last_now_ns: Option<u64>,
}

impl<const SLOTS: usize> SetpointFragmentAssembler<SLOTS> {
    pub const fn new() -> Self {
        Self {
            slots: [FragmentSlot::EMPTY; SLOTS],
            last_now_ns: None,
        }
    }

    pub fn expire(&mut self, now_ns: u64, timeout_ns: u64) -> Result<usize, FragmentAssemblyError> {
        if timeout_ns == 0 {
            return Err(FragmentAssemblyError::InvalidTimeout);
        }
        if let Some(previous) = self.last_now_ns {
            if now_ns < previous {
                return Err(FragmentAssemblyError::ClockRegression);
            }
        }
        self.last_now_ns = Some(now_ns);
        let mut expired = 0;
        for slot in self.slots.iter_mut() {
            if slot.active
                && now_ns >= slot.last_activity_ns
                && now_ns - slot.last_activity_ns >= timeout_ns
            {
                *slot = FragmentSlot::EMPTY;
                expired += 1;
            }
        }
        Ok(expired)
    }

    pub fn push(
        &mut self,
        message: IpcArgs,
        now_ns: u64,
        timeout_ns: u64,
    ) -> Result<Option<SetpointWire>, FragmentAssemblyError> {
        self.push_from(u64::MAX, message, now_ns, timeout_ns)
    }

    /// Sender-aware variant: correlation IDs are scoped to kernel-stamped PID,
    /// preventing two authorized peers with the same ID from cross-assembling.
    pub fn push_from(
        &mut self,
        sender_pid: u64,
        message: IpcArgs,
        now_ns: u64,
        timeout_ns: u64,
    ) -> Result<Option<SetpointWire>, FragmentAssemblyError> {
        if sender_pid == 0 {
            return Err(FragmentAssemblyError::InvalidSenderPid);
        }
        self.expire(now_ns, timeout_ns)?;
        let envelope =
            BridgeEnvelope::decode(message).map_err(|_| FragmentAssemblyError::InvalidEnvelope)?;
        if envelope.message_type != IpcTypeCode::Request
            || envelope.opcode != BridgeOpcode::SubmitSetpoint
        {
            return Err(FragmentAssemblyError::InvalidEnvelope);
        }
        let word = envelope.scalar;
        let index = (word >> 56) as usize;
        if index >= SETPOINT_FRAGMENT_COUNT {
            return Err(FragmentAssemblyError::InvalidFragmentIndex);
        }
        let packed = word & 0x00FF_FFFF_FFFF_FFFF;
        let offset = index * SETPOINT_FRAGMENT_DATA_BYTES;
        let count = core::cmp::min(SETPOINT_FRAGMENT_DATA_BYTES, SETPOINT_WIRE_LEN - offset);
        if count < SETPOINT_FRAGMENT_DATA_BYTES && (packed >> (count * 8)) != 0 {
            return Err(FragmentAssemblyError::NonzeroPadding);
        }

        let slot_index = if let Some(found) = self.slots.iter().position(|slot| {
            slot.active
                && slot.correlation_id == envelope.correlation_id
                && slot.sender_pid == sender_pid
        }) {
            found
        } else if let Some(free) = self.slots.iter().position(|slot| !slot.active) {
            self.slots[free] = FragmentSlot {
                active: true,
                correlation_id: envelope.correlation_id,
                sender_pid,
                last_activity_ns: now_ns,
                received_mask: 0,
                payload: [0; SETPOINT_WIRE_LEN],
            };
            free
        } else {
            return Err(FragmentAssemblyError::CapacityFull);
        };

        let slot = &mut self.slots[slot_index];
        if now_ns < slot.last_activity_ns {
            return Err(FragmentAssemblyError::ClockRegression);
        }
        let mask = 1_u8 << index;
        let mut byte_index = 0;
        while byte_index < count {
            let byte = ((packed >> (byte_index * 8)) & 0xFF) as u8;
            let destination = offset + byte_index;
            if (slot.received_mask & mask) != 0 {
                if slot.payload[destination] != byte {
                    return Err(FragmentAssemblyError::ConflictingDuplicate);
                }
            } else {
                slot.payload[destination] = byte;
            }
            byte_index += 1;
        }
        slot.received_mask |= mask;
        slot.last_activity_ns = now_ns;
        if slot.received_mask == ((1_u8 << SETPOINT_FRAGMENT_COUNT) - 1) {
            let decoded =
                SetpointWire::decode(&slot.payload).map_err(FragmentAssemblyError::InvalidPayload);
            *slot = FragmentSlot::EMPTY;
            return decoded.map(Some);
        }
        Ok(None)
    }
}

impl<const SLOTS: usize> Default for SetpointFragmentAssembler<SLOTS> {
    fn default() -> Self {
        Self::new()
    }
}

impl SetpointWire {
    pub fn encode_fragments(
        self,
        correlation_id: u32,
    ) -> Result<[IpcArgs; SETPOINT_FRAGMENT_COUNT], TypedPayloadError> {
        let payload = self.encode()?;
        let mut fragments = [IpcArgs {
            message_type: IpcTypeCode::Request,
            arg0: 0,
            arg1: 0,
            arg2: 0,
        }; SETPOINT_FRAGMENT_COUNT];
        let mut index = 0;
        while index < SETPOINT_FRAGMENT_COUNT {
            let envelope = BridgeEnvelope {
                message_type: IpcTypeCode::Request,
                opcode: BridgeOpcode::SubmitSetpoint,
                correlation_id,
                scalar: 0,
            }
            .encode()
            .map_err(|_| TypedPayloadError::InvalidFragmentEnvelope)?;
            let mut packed = 0_u64;
            let mut byte_index = 0;
            while byte_index < SETPOINT_FRAGMENT_DATA_BYTES {
                let offset = index * SETPOINT_FRAGMENT_DATA_BYTES + byte_index;
                if offset < SETPOINT_WIRE_LEN {
                    packed |= (payload[offset] as u64) << (byte_index * 8);
                }
                byte_index += 1;
            }
            let fragment_word = ((index as u64) << 56) | packed;
            fragments[index] = IpcArgs {
                message_type: envelope.message_type,
                arg0: envelope.arg0,
                arg1: fragment_word,
                arg2: 0,
            };
            index += 1;
        }
        Ok(fragments)
    }

    pub fn decode_fragments(fragments: &[IpcArgs]) -> Result<Self, TypedPayloadError> {
        if fragments.len() != SETPOINT_FRAGMENT_COUNT {
            return Err(TypedPayloadError::InvalidFragmentCount);
        }
        let mut payload = [0_u8; SETPOINT_WIRE_LEN];
        let mut expected_correlation = None;
        let mut index = 0;
        while index < SETPOINT_FRAGMENT_COUNT {
            let envelope = BridgeEnvelope::decode(fragments[index])
                .map_err(|_| TypedPayloadError::InvalidFragmentEnvelope)?;
            if envelope.message_type != IpcTypeCode::Request
                || envelope.opcode != BridgeOpcode::SubmitSetpoint
            {
                return Err(TypedPayloadError::InvalidFragmentEnvelope);
            }
            if let Some(correlation) = expected_correlation {
                if envelope.correlation_id != correlation {
                    return Err(TypedPayloadError::FragmentCorrelationMismatch);
                }
            } else {
                expected_correlation = Some(envelope.correlation_id);
            }
            let fragment_word = envelope.scalar;
            if (fragment_word >> 56) as usize != index {
                return Err(TypedPayloadError::InvalidFragmentIndex);
            }
            let packed = fragment_word & 0x00FF_FFFF_FFFF_FFFF;
            let count = core::cmp::min(
                SETPOINT_FRAGMENT_DATA_BYTES,
                SETPOINT_WIRE_LEN - index * SETPOINT_FRAGMENT_DATA_BYTES,
            );
            if count < SETPOINT_FRAGMENT_DATA_BYTES && (packed >> (count * 8)) != 0 {
                return Err(TypedPayloadError::NonzeroFragmentPadding);
            }
            let mut byte_index = 0;
            while byte_index < count {
                let offset = index * SETPOINT_FRAGMENT_DATA_BYTES + byte_index;
                payload[offset] = ((packed >> (byte_index * 8)) & 0xFF) as u8;
                byte_index += 1;
            }
            index += 1;
        }
        Self::decode(&payload)
    }

    pub fn send_over<T: IpcTransport>(
        self,
        transport: &mut T,
        endpoint: u64,
        correlation_id: u32,
    ) -> Result<(), SetpointSendError<T::Error>> {
        let fragments = self
            .encode_fragments(correlation_id)
            .map_err(SetpointSendError::InvalidPayload)?;
        for (index, fragment) in fragments.iter().enumerate() {
            if let Err(error) = transport.send(
                endpoint,
                fragment.message_type,
                fragment.arg0,
                fragment.arg1,
            ) {
                return Err(SetpointSendError::Transport {
                    fragment_index: index as u8,
                    error,
                });
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fragment_assembler_reassembles_interleaved_sender_groups_with_same_correlation() {
        let first = SetpointWire {
            timestamp_ns: 1,
            mode: constantine_types::ControlMode::Position,
            position_m: constantine_types::Vec3::new(1.0, 0.0, 0.0),
            velocity_m_s: constantine_types::Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let second = SetpointWire {
            timestamp_ns: 2,
            mode: constantine_types::ControlMode::Velocity,
            position_m: constantine_types::Vec3::new(2.0, 0.0, 0.0),
            velocity_m_s: constantine_types::Vec3::new(0.5, 0.0, 0.0),
            yaw_rad: 0.25,
            yaw_rate_rad_s: 0.1,
        };
        let a = first.encode_fragments(100).unwrap();
        let b = second.encode_fragments(100).unwrap();
        let mut assembler = SetpointFragmentAssembler::<2>::new();
        for index in 0..SETPOINT_FRAGMENT_COUNT {
            let result_a = assembler
                .push_from(501, a[index], 10 + index as u64, 1000)
                .unwrap();
            let result_b = assembler
                .push_from(502, b[index], 11 + index as u64, 1000)
                .unwrap();
            if index + 1 == SETPOINT_FRAGMENT_COUNT {
                assert_eq!(result_a, Some(first));
                assert_eq!(result_b, Some(second));
            } else {
                assert_eq!(result_a, None);
                assert_eq!(result_b, None);
            }
        }
    }

    #[test]
    fn fragment_assembler_duplicate_is_idempotent_but_conflicts_fail_closed() {
        let base = SetpointWire {
            timestamp_ns: 1,
            mode: constantine_types::ControlMode::Disarmed,
            position_m: constantine_types::Vec3::ZERO,
            velocity_m_s: constantine_types::Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let changed = SetpointWire {
            timestamp_ns: 2,
            ..base
        };
        let a = base.encode_fragments(300).unwrap();
        let b = changed.encode_fragments(300).unwrap();
        let mut assembler = SetpointFragmentAssembler::<1>::new();
        assert_eq!(assembler.push(a[0], 1, 100), Ok(None));
        assert_eq!(assembler.push(a[0], 2, 100), Ok(None));
        assert_eq!(
            assembler.push(b[0], 3, 100),
            Err(FragmentAssemblyError::ConflictingDuplicate)
        );
    }

    #[test]
    fn fragment_assembler_capacity_and_timeout_release_partial_group() {
        let value = SetpointWire {
            timestamp_ns: 5,
            mode: constantine_types::ControlMode::Disarmed,
            position_m: constantine_types::Vec3::ZERO,
            velocity_m_s: constantine_types::Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let fragments_a = value.encode_fragments(200).unwrap();
        let fragments_b = value.encode_fragments(201).unwrap();
        let mut assembler = SetpointFragmentAssembler::<1>::new();
        assert_eq!(
            assembler.push_from(0, fragments_a[0], 1, 10),
            Err(FragmentAssemblyError::InvalidSenderPid)
        );
        assert_eq!(assembler.push(fragments_a[0], 1, 10), Ok(None));
        assert_eq!(
            assembler.push(fragments_b[0], 2, 10),
            Err(FragmentAssemblyError::CapacityFull)
        );
        assert_eq!(assembler.expire(11, 10), Ok(1));
        assert_eq!(assembler.push(fragments_b[0], 12, 10), Ok(None));
        assert_eq!(
            assembler.expire(11, 10),
            Err(FragmentAssemblyError::ClockRegression)
        );
        assert_eq!(
            assembler.expire(12, 0),
            Err(FragmentAssemblyError::InvalidTimeout)
        );
    }

    #[derive(Clone, Copy, Debug, Eq, PartialEq)]
    enum MockTransportError {
        Injected,
    }

    struct MockTransport {
        messages: [Option<IpcArgs>; SETPOINT_FRAGMENT_COUNT],
        sent: usize,
        fail_at: Option<usize>,
    }

    impl IpcTransport for MockTransport {
        type Error = MockTransportError;
        fn send(
            &mut self,
            _endpoint: u64,
            message_type: IpcTypeCode,
            header_word: u64,
            payload_word: u64,
        ) -> Result<(), Self::Error> {
            if self.fail_at == Some(self.sent) {
                self.sent += 1;
                return Err(MockTransportError::Injected);
            }
            self.messages[self.sent] = Some(IpcArgs {
                message_type,
                arg0: header_word,
                arg1: payload_word,
                arg2: 0,
            });
            self.sent += 1;
            Ok(())
        }
    }

    #[test]
    fn typed_setpoint_sender_emits_all_fragments_through_transport_trait() {
        let value = SetpointWire {
            timestamp_ns: 123,
            mode: constantine_types::ControlMode::Velocity,
            position_m: constantine_types::Vec3::new(2.0, 1.0, 0.0),
            velocity_m_s: constantine_types::Vec3::new(0.0, 0.5, 0.0),
            yaw_rad: 0.25,
            yaw_rate_rad_s: 0.1,
        };
        let mut transport = MockTransport {
            messages: [None; SETPOINT_FRAGMENT_COUNT],
            sent: 0,
            fail_at: None,
        };
        value.send_over(&mut transport, 55, 88).unwrap();
        assert_eq!(transport.sent, SETPOINT_FRAGMENT_COUNT);
        let packets = transport.messages.map(|item| item.unwrap());
        assert_eq!(SetpointWire::decode_fragments(&packets).unwrap(), value);
    }

    #[test]
    fn typed_setpoint_sender_reports_partial_transport_failure_index() {
        let value = SetpointWire {
            timestamp_ns: 123,
            mode: constantine_types::ControlMode::Disarmed,
            position_m: constantine_types::Vec3::ZERO,
            velocity_m_s: constantine_types::Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let mut transport = MockTransport {
            messages: [None; SETPOINT_FRAGMENT_COUNT],
            sent: 0,
            fail_at: Some(3),
        };
        assert_eq!(
            value.send_over(&mut transport, 55, 88),
            Err(SetpointSendError::Transport {
                fragment_index: 3,
                error: MockTransportError::Injected
            })
        );
        assert_eq!(transport.sent, 4);
    }

    #[test]
    fn typed_setpoint_fragment_roundtrip_matches_native_two_word_ipc() {
        let setpoint = SetpointWire {
            timestamp_ns: 42,
            mode: constantine_types::ControlMode::Position,
            position_m: constantine_types::Vec3::new(1.0, 2.0, 3.0),
            velocity_m_s: constantine_types::Vec3::new(0.1, 0.2, 0.3),
            yaw_rad: 0.5,
            yaw_rate_rad_s: -0.25,
        };
        let fragments = setpoint.encode_fragments(0x1234).unwrap();
        assert_eq!(fragments.len(), 7);
        for fragment in fragments {
            assert_eq!(fragment.arg2, 0);
        }
        assert_eq!(
            SetpointWire::decode_fragments(&fragments).unwrap(),
            setpoint
        );
    }

    #[test]
    fn typed_setpoint_fragments_reject_reorder_correlation_and_padding() {
        let setpoint = SetpointWire {
            timestamp_ns: 42,
            mode: constantine_types::ControlMode::Disarmed,
            position_m: constantine_types::Vec3::ZERO,
            velocity_m_s: constantine_types::Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let mut fragments = setpoint.encode_fragments(7).unwrap();
        fragments.swap(0, 1);
        assert_eq!(
            SetpointWire::decode_fragments(&fragments),
            Err(TypedPayloadError::InvalidFragmentIndex)
        );
        fragments = setpoint.encode_fragments(7).unwrap();
        fragments[1].arg0 = (fragments[1].arg0 & !0xFFFF_FFFF) | 8;
        assert_eq!(
            SetpointWire::decode_fragments(&fragments),
            Err(TypedPayloadError::FragmentCorrelationMismatch)
        );
        fragments = setpoint.encode_fragments(7).unwrap();
        fragments[6].arg1 |= 1_u64 << 16;
        assert_eq!(
            SetpointWire::decode_fragments(&fragments),
            Err(TypedPayloadError::NonzeroFragmentPadding)
        );
        assert_eq!(
            SetpointWire::decode_fragments(&fragments[..6]),
            Err(TypedPayloadError::InvalidFragmentCount)
        );
    }

    #[test]
    fn typed_setpoint_wire_roundtrip_is_exact() {
        let value = constantine_types::ControlSetpoint {
            timestamp: constantine_types::TimestampNs(0x0102_0304_0506_0708),
            mode: constantine_types::ControlMode::Velocity,
            position_m: constantine_types::Vec3::new(1.25, -2.5, 3.75),
            velocity_m_s: constantine_types::Vec3::new(0.5, 0.0, -0.25),
            yaw_rad: 1.0,
            yaw_rate_rad_s: -0.125,
        };
        let encoded = SetpointWire::from_setpoint(value).encode().unwrap();
        assert_eq!(&encoded[0..8], &value.timestamp.0.to_le_bytes());
        assert_eq!(encoded[8], 2);
        assert_eq!(encoded[9], SETPOINT_WIRE_VERSION);
        assert_eq!(&encoded[10..12], &[0, 0]);
        let decoded = SetpointWire::decode(&encoded).unwrap().to_setpoint();
        assert_eq!(decoded, value);
    }

    #[test]
    fn typed_setpoint_rejects_bad_length_reserved_mode_and_nonfinite() {
        let value = SetpointWire {
            timestamp_ns: 1,
            mode: constantine_types::ControlMode::Disarmed,
            position_m: constantine_types::Vec3::ZERO,
            velocity_m_s: constantine_types::Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let mut bytes = value.encode().unwrap();
        assert_eq!(
            SetpointWire::decode(&bytes[..43]),
            Err(TypedPayloadError::InvalidLength)
        );
        bytes[10] = 1;
        assert_eq!(
            SetpointWire::decode(&bytes),
            Err(TypedPayloadError::NonzeroReservedBytes)
        );
        bytes[10] = 0;
        bytes[9] = 2;
        assert_eq!(
            SetpointWire::decode(&bytes),
            Err(TypedPayloadError::UnsupportedVersion)
        );
        bytes[9] = SETPOINT_WIRE_VERSION;
        bytes[8] = 99;
        assert_eq!(
            SetpointWire::decode(&bytes),
            Err(TypedPayloadError::InvalidControlMode)
        );
        bytes[8] = 0;
        bytes[12..16].copy_from_slice(&f32::NAN.to_bits().to_le_bytes());
        assert_eq!(
            SetpointWire::decode(&bytes),
            Err(TypedPayloadError::NonFiniteValue)
        );
        let bad = SetpointWire {
            yaw_rad: f32::INFINITY,
            ..value
        };
        assert_eq!(bad.encode(), Err(TypedPayloadError::NonFiniteValue));
    }

    #[test]
    fn envelope_roundtrip_preserves_fields() {
        let original = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::SubmitSetpoint,
            correlation_id: 0x1234,
            scalar: 0xABCD,
        };
        assert_eq!(
            BridgeEnvelope::decode(original.encode().unwrap()),
            Ok(original)
        );
    }

    #[test]
    fn ipc_type_numbers_match_aera_source_mapping() {
        assert_eq!(IpcTypeCode::from_raw(1), Ok(IpcTypeCode::Notify));
        assert_eq!(IpcTypeCode::from_raw(2), Ok(IpcTypeCode::Request));
        assert_eq!(IpcTypeCode::from_raw(3), Ok(IpcTypeCode::Response));
        assert_eq!(IpcTypeCode::from_raw(4), Ok(IpcTypeCode::DeviceIo));
        let device = BridgeEnvelope {
            message_type: IpcTypeCode::DeviceIo,
            opcode: BridgeOpcode::DeviceCommand,
            correlation_id: 7,
            scalar: 0x55,
        };
        assert_eq!(BridgeEnvelope::decode(device.encode().unwrap()), Ok(device));
    }

    #[test]
    fn rejects_unknown_ipc_type() {
        assert_eq!(IpcTypeCode::from_raw(0), Err(BridgeError::InvalidIpcType));
    }

    #[test]
    fn rejects_bad_magic() {
        let mut args = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::Ping,
            correlation_id: 1,
            scalar: 0,
        }
        .encode()
        .unwrap();
        args.arg0 ^= 1_u64 << 48;
        assert_eq!(BridgeEnvelope::decode(args), Err(BridgeError::InvalidMagic));
    }

    #[test]
    fn rejects_bad_version() {
        let mut args = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::Ping,
            correlation_id: 1,
            scalar: 0,
        }
        .encode()
        .unwrap();
        args.arg0 = (args.arg0 & !(0xFF_u64 << 40)) | (2_u64 << 40);
        assert_eq!(
            BridgeEnvelope::decode(args),
            Err(BridgeError::InvalidVersion)
        );
    }

    #[test]
    fn rejects_unknown_opcode() {
        let mut args = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::Ping,
            correlation_id: 1,
            scalar: 0,
        }
        .encode()
        .unwrap();
        args.arg0 = (args.arg0 & !(0xFF_u64 << 32)) | (99_u64 << 32);
        assert_eq!(
            BridgeEnvelope::decode(args),
            Err(BridgeError::InvalidOpcode)
        );
    }

    #[test]
    fn correlation_id_and_scalar_roundtrip_use_native_two_word_layout() {
        let envelope = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::GetHealth,
            correlation_id: u32::MAX,
            scalar: 0xAABB_CCDD_EEFF_1122,
        };
        let args = envelope.encode().unwrap();
        assert_eq!(args.arg2, 0);
        assert_eq!(BridgeEnvelope::decode(args), Ok(envelope));
    }

    #[test]
    fn rejects_ipc_type_opcode_mismatch() {
        let envelope = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::EmergencyStop,
            correlation_id: 1,
            scalar: 0,
        };
        assert_eq!(envelope.encode(), Err(BridgeError::InvalidIpcTypeForOpcode));
        let mut inbound = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::Ping,
            correlation_id: 1,
            scalar: 0,
        }
        .encode()
        .unwrap();
        inbound.message_type = IpcTypeCode::Notify;
        assert_eq!(
            BridgeEnvelope::decode(inbound),
            Err(BridgeError::InvalidIpcTypeForOpcode)
        );
    }

    #[test]
    fn rejects_nonzero_reserved_bits() {
        let mut args = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::Ping,
            correlation_id: 1,
            scalar: 0,
        }
        .encode()
        .unwrap();
        args.arg2 = 1;
        assert_eq!(
            BridgeEnvelope::decode(args),
            Err(BridgeError::InvalidReservedBits)
        );
    }

    #[test]
    fn received_message_keeps_kernel_sender_identity() {
        let envelope = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::GetHealth,
            correlation_id: 9,
            scalar: 0,
        };
        let received = ReceivedIpcMessage {
            sender_pid: 77,
            args: envelope.encode().unwrap(),
        };
        assert_eq!(received.sender_pid, 77);
        assert_eq!(received.decode_envelope(), Ok(envelope));
        assert_eq!(received.decode_for_sender(77), Ok(envelope));
        assert_eq!(
            received.decode_for_sender(78),
            Err(BridgeError::UnauthorizedSender)
        );
    }

    #[test]
    fn rejects_zero_sender_pid() {
        let envelope = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::Ping,
            correlation_id: 1,
            scalar: 0,
        };
        let received = ReceivedIpcMessage {
            sender_pid: 0,
            args: envelope.encode().unwrap(),
        };
        assert_eq!(
            received.decode_envelope(),
            Err(BridgeError::InvalidSenderPid)
        );
    }

    fn test_message(value: u64) -> ReceivedIpcMessage {
        ReceivedIpcMessage {
            sender_pid: value + 100,
            args: BridgeEnvelope {
                message_type: IpcTypeCode::Request,
                opcode: BridgeOpcode::Ping,
                correlation_id: value as u32,
                scalar: value,
            }
            .encode()
            .unwrap(),
        }
    }

    #[test]
    fn mock_endpoint_queue_preserves_fifo_order() {
        let mut q = MockEndpointQueue::<3>::new();
        q.push(test_message(1)).unwrap();
        q.push(test_message(2)).unwrap();
        q.push(test_message(3)).unwrap();
        assert_eq!(q.pop(), Some(test_message(1)));
        assert_eq!(q.pop(), Some(test_message(2)));
        assert_eq!(q.pop(), Some(test_message(3)));
        assert_eq!(q.pop(), None);
        assert!(q.is_empty());
    }

    #[test]
    fn mock_endpoint_queue_reports_full() {
        let mut q = MockEndpointQueue::<2>::new();
        q.push(test_message(1)).unwrap();
        q.push(test_message(2)).unwrap();
        assert_eq!(q.push(test_message(3)), Err(QueueError::Full));
        assert_eq!(q.len(), 2);
    }

    #[test]
    fn mock_endpoint_queue_wraparound_retains_order() {
        let mut q = MockEndpointQueue::<2>::new();
        q.push(test_message(1)).unwrap();
        q.push(test_message(2)).unwrap();
        assert_eq!(q.pop(), Some(test_message(1)));
        q.push(test_message(3)).unwrap();
        assert_eq!(q.pop(), Some(test_message(2)));
        assert_eq!(q.pop(), Some(test_message(3)));
    }

    #[test]
    fn mock_endpoint_queue_zero_capacity_fails() {
        let mut q = MockEndpointQueue::<0>::new();
        assert_eq!(q.push(test_message(1)), Err(QueueError::ZeroCapacity));
        assert_eq!(q.pop(), None);
        assert!(q.is_full());
    }

    #[test]
    fn rights_attenuation_accepts_nonempty_subset() {
        let parent = RightsMask::new(0b1111);
        let child = RightsMask::new(0b0101);
        assert_eq!(RightsMask::attenuate(parent, child), Ok(child));
    }

    #[test]
    fn rights_attenuation_rejects_amplification() {
        assert_eq!(
            RightsMask::attenuate(RightsMask::new(0b0011), RightsMask::new(0b0101)),
            Err(RightsError::RightsAmplification)
        );
    }

    #[test]
    fn rights_attenuation_rejects_empty_rights() {
        assert_eq!(
            RightsMask::attenuate(RightsMask::new(0b1111), RightsMask::new(0)),
            Err(RightsError::EmptyRights)
        );
    }
}
