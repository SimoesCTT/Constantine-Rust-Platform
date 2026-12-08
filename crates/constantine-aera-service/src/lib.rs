#![no_std]
//! Bounded, peer-allowlisted AERA request service with a safety-gated setpoint path.
//! Endpoint provisioning and process startup remain platform/bootstrap responsibilities.

use constantine_adapters::{RouteOutcome, RouterError, SafeCommandRouter};
use constantine_aera_bridge::{
    BridgeEnvelope, BridgeError, BridgeOpcode, FragmentAssemblyError, IpcTransport, IpcTypeCode,
    ReceivedIpcMessage, SetpointFragmentAssembler, SetpointWire,
};
use constantine_health::{SensorHealthSnapshot, SensorRequirements};
use constantine_safety::SafetyLimits;
use constantine_types::{ControlMode, ControlSetpoint, VehicleState};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PeerPolicyError {
    ZeroPid,
    DuplicatePid,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PeerAllowlist<const N: usize> {
    pids: [u64; N],
}

impl<const N: usize> PeerAllowlist<N> {
    pub fn new(pids: [u64; N]) -> Result<Self, PeerPolicyError> {
        let mut i = 0;
        while i < N {
            if pids[i] == 0 {
                return Err(PeerPolicyError::ZeroPid);
            }
            let mut j = i + 1;
            while j < N {
                if pids[i] == pids[j] {
                    return Err(PeerPolicyError::DuplicatePid);
                }
                j += 1;
            }
            i += 1;
        }
        Ok(Self { pids })
    }

    pub const fn allows(&self, pid: u64) -> bool {
        let mut i = 0;
        while i < N {
            if self.pids[i] == pid {
                return true;
            }
            i += 1;
        }
        false
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ServiceConfigError {
    ZeroFragmentTimeout,
}

#[repr(u64)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ServiceStatus {
    Accepted = 0,
    Disarmed = 1,
    EmergencyStopLatched = 2,
    MotionInhibited = 3,
    SafetyRejected = 4,
    SensorHealthRejected = 5,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ServiceOutcome {
    PingReplied,
    HealthReplied,
    SetpointFragmentPending,
    SetpointResponseSent(ServiceStatus),
    EmergencyStopHandled,
    TelemetryReadyHandled,
    DeviceCommandHandled,
}

#[derive(Debug, Eq, PartialEq)]
pub enum ServiceError<BackendError, TransportError> {
    UnauthorizedSender,
    InvalidEnvelope(BridgeError),
    UnexpectedMessage,
    FragmentAssembly(FragmentAssemblyError),
    Backend(BackendError),
    Transport(TransportError),
}

/// Hardware/platform boundary. State/heartbeat timestamps must share the
/// monotonic clock domain passed to `handle`. Motion commands are only sent to
/// `apply_setpoint` after the service-owned SafeCommandRouter admits them. The emergency-stop
/// hook should reach an independent stop mechanism wherever available.
pub trait ServiceBackend {
    type Error;
    fn current_state(&mut self, now_ns: u64) -> Result<VehicleState, Self::Error>;
    fn sensor_health(&mut self, now_ns: u64) -> Result<SensorHealthSnapshot, Self::Error>;
    fn sensor_requirements(&mut self) -> Result<SensorRequirements, Self::Error>;
    fn safety_limits(&mut self) -> Result<SafetyLimits, Self::Error>;
    fn apply_setpoint(&mut self, setpoint: ControlSetpoint) -> Result<(), Self::Error>;
    fn command_neutral(&mut self) -> Result<(), Self::Error>;
    fn trigger_emergency_stop(&mut self, sender_pid: u64) -> Result<(), Self::Error>;
    fn health_word(&mut self, sender_pid: u64) -> Result<u64, Self::Error>;
    fn telemetry_ready(&mut self, sender_pid: u64, scalar: u64) -> Result<(), Self::Error>;
    fn device_command(&mut self, sender_pid: u64, scalar: u64) -> Result<(), Self::Error>;
}

#[derive(Debug, Eq, PartialEq)]
enum ResponseSendError<E> {
    InvalidEnvelope(BridgeError),
    Transport(E),
}

pub struct AeraRobotService<const ASSEMBLER_SLOTS: usize, const PEERS: usize> {
    peers: PeerAllowlist<PEERS>,
    assembler: SetpointFragmentAssembler<ASSEMBLER_SLOTS>,
    router: SafeCommandRouter,
    fragment_timeout_ns: u64,
}

impl<const ASSEMBLER_SLOTS: usize, const PEERS: usize> AeraRobotService<ASSEMBLER_SLOTS, PEERS> {
    pub fn new(
        peers: PeerAllowlist<PEERS>,
        fragment_timeout_ns: u64,
    ) -> Result<Self, ServiceConfigError> {
        if fragment_timeout_ns == 0 {
            return Err(ServiceConfigError::ZeroFragmentTimeout);
        }
        Ok(Self {
            peers,
            assembler: SetpointFragmentAssembler::new(),
            router: SafeCommandRouter::new(),
            fragment_timeout_ns,
        })
    }

    pub const fn stop_is_engaged(&self) -> bool {
        self.router.stop_is_engaged()
    }

    /// Timer hook for the service loop: expire incomplete setpoint groups even
    /// when the endpoint has gone quiet and no additional fragment arrives.
    pub fn expire_fragment_groups(&mut self, now_ns: u64) -> Result<usize, FragmentAssemblyError> {
        self.assembler.expire(now_ns, self.fragment_timeout_ns)
    }

    /// Explicit local/operator acknowledgement; no remote IPC opcode clears the latch.
    pub fn acknowledge_stop(
        &mut self,
        state_valid: bool,
        manual_ack: bool,
    ) -> Result<(), RouterError> {
        self.router.acknowledge_stop(state_valid, manual_ack)
    }

    pub fn handle<T: IpcTransport, B: ServiceBackend>(
        &mut self,
        endpoint: u64,
        message: ReceivedIpcMessage,
        now_ns: u64,
        transport: &mut T,
        backend: &mut B,
    ) -> Result<ServiceOutcome, ServiceError<B::Error, T::Error>> {
        if message.sender_pid == 0 || !self.peers.allows(message.sender_pid) {
            return Err(ServiceError::UnauthorizedSender);
        }
        let envelope = message
            .decode_envelope()
            .map_err(ServiceError::InvalidEnvelope)?;
        match (envelope.message_type, envelope.opcode) {
            (IpcTypeCode::Request, BridgeOpcode::Ping) => {
                self.send_response(endpoint, envelope, envelope.scalar, transport)
                    .map_err(Self::map_response_error)?;
                Ok(ServiceOutcome::PingReplied)
            }
            (IpcTypeCode::Request, BridgeOpcode::GetHealth) => {
                let health = backend
                    .health_word(message.sender_pid)
                    .map_err(ServiceError::Backend)?;
                self.send_response(endpoint, envelope, health, transport)
                    .map_err(Self::map_response_error)?;
                Ok(ServiceOutcome::HealthReplied)
            }
            (IpcTypeCode::Request, BridgeOpcode::SubmitSetpoint) => {
                let complete = self
                    .assembler
                    .push_from(
                        message.sender_pid,
                        message.args,
                        now_ns,
                        self.fragment_timeout_ns,
                    )
                    .map_err(ServiceError::FragmentAssembly)?;
                let Some(setpoint) = complete else {
                    return Ok(ServiceOutcome::SetpointFragmentPending);
                };
                let status = self
                    .route_setpoint(message.sender_pid, setpoint, now_ns, backend)
                    .map_err(ServiceError::Backend)?;
                self.send_response(endpoint, envelope, status as u64, transport)
                    .map_err(Self::map_response_error)?;
                Ok(ServiceOutcome::SetpointResponseSent(status))
            }
            (IpcTypeCode::Notify, BridgeOpcode::EmergencyStop) => {
                self.router.engage_stop();
                backend
                    .trigger_emergency_stop(message.sender_pid)
                    .map_err(ServiceError::Backend)?;
                backend.command_neutral().map_err(ServiceError::Backend)?;
                Ok(ServiceOutcome::EmergencyStopHandled)
            }
            (IpcTypeCode::Notify, BridgeOpcode::TelemetryReady) => {
                backend
                    .telemetry_ready(message.sender_pid, envelope.scalar)
                    .map_err(ServiceError::Backend)?;
                Ok(ServiceOutcome::TelemetryReadyHandled)
            }
            (IpcTypeCode::DeviceIo, BridgeOpcode::DeviceCommand) => {
                backend
                    .device_command(message.sender_pid, envelope.scalar)
                    .map_err(ServiceError::Backend)?;
                Ok(ServiceOutcome::DeviceCommandHandled)
            }
            _ => Err(ServiceError::UnexpectedMessage),
        }
    }

    fn route_setpoint<B: ServiceBackend>(
        &mut self,
        sender_pid: u64,
        wire: SetpointWire,
        now_ns: u64,
        backend: &mut B,
    ) -> Result<ServiceStatus, B::Error> {
        let command = wire.to_setpoint();
        if command.mode == ControlMode::EmergencyStop {
            self.router.engage_stop();
            backend.trigger_emergency_stop(sender_pid)?;
            backend.command_neutral()?;
            return Ok(ServiceStatus::EmergencyStopLatched);
        }
        if command.mode == ControlMode::Disarmed {
            backend.command_neutral()?;
            return Ok(ServiceStatus::Disarmed);
        }
        let state = backend.current_state(now_ns)?;
        let health = backend.sensor_health(now_ns)?;
        let requirements = backend.sensor_requirements()?;
        let limits = backend.safety_limits()?;
        match self
            .router
            .route(&state, command, now_ns, limits, health, requirements)
        {
            Ok(RouteOutcome::Accepted(accepted)) => {
                if let Err(error) = backend.apply_setpoint(accepted) {
                    self.router.engage_stop();
                    let _ = backend.trigger_emergency_stop(sender_pid);
                    let _ = backend.command_neutral();
                    return Err(error);
                }
                Ok(ServiceStatus::Accepted)
            }
            Ok(RouteOutcome::Disarmed) => {
                backend.command_neutral()?;
                Ok(ServiceStatus::Disarmed)
            }
            Ok(RouteOutcome::EmergencyStopLatched) => {
                backend.trigger_emergency_stop(sender_pid)?;
                backend.command_neutral()?;
                Ok(ServiceStatus::EmergencyStopLatched)
            }
            Err(RouterError::MotionInhibited) => Ok(ServiceStatus::MotionInhibited),
            Err(RouterError::SensorHealthRejected) => Ok(ServiceStatus::SensorHealthRejected),
            Err(RouterError::SafetyRejected(_)) => Ok(ServiceStatus::SafetyRejected),
        }
    }

    fn send_response<T: IpcTransport>(
        &self,
        endpoint: u64,
        request: BridgeEnvelope,
        scalar: u64,
        transport: &mut T,
    ) -> Result<(), ResponseSendError<T::Error>> {
        let response = BridgeEnvelope {
            message_type: IpcTypeCode::Response,
            opcode: request.opcode,
            correlation_id: request.correlation_id,
            scalar,
        }
        .encode()
        .map_err(ResponseSendError::InvalidEnvelope)?;
        transport
            .send(
                endpoint,
                response.message_type,
                response.arg0,
                response.arg1,
            )
            .map_err(ResponseSendError::Transport)
    }

    fn map_response_error<BError, TError>(
        error: ResponseSendError<TError>,
    ) -> ServiceError<BError, TError> {
        match error {
            ResponseSendError::InvalidEnvelope(error) => ServiceError::InvalidEnvelope(error),
            ResponseSendError::Transport(error) => ServiceError::Transport(error),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use constantine_aera_bridge::{BridgeOpcode, IpcArgs};
    use constantine_types::{Pose3, Quaternion, TimestampNs, Vec3};

    #[derive(Clone, Copy, Debug, Eq, PartialEq)]
    enum MockTransportError {
        Full,
    }

    struct MockTransport {
        messages: [Option<IpcArgs>; 8],
        count: usize,
    }
    impl MockTransport {
        fn new() -> Self {
            Self {
                messages: [None; 8],
                count: 0,
            }
        }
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
            if self.count == self.messages.len() {
                return Err(MockTransportError::Full);
            }
            self.messages[self.count] = Some(IpcArgs {
                message_type,
                arg0: header_word,
                arg1: payload_word,
                arg2: 0,
            });
            self.count += 1;
            Ok(())
        }
    }

    #[derive(Clone, Copy, Debug, Eq, PartialEq)]
    enum MockBackendError {
        Failed,
    }

    struct MockBackend {
        applied: usize,
        neutral: usize,
        estops: usize,
        telemetry: usize,
        device_commands: usize,
        fail_apply: bool,
    }
    impl MockBackend {
        fn new() -> Self {
            Self {
                applied: 0,
                neutral: 0,
                estops: 0,
                telemetry: 0,
                device_commands: 0,
                fail_apply: false,
            }
        }
    }
    impl ServiceBackend for MockBackend {
        type Error = MockBackendError;
        fn current_state(&mut self, now_ns: u64) -> Result<VehicleState, Self::Error> {
            Ok(VehicleState {
                timestamp: TimestampNs(now_ns),
                state_valid: true,
                pose: Pose3 {
                    orientation: Quaternion::IDENTITY,
                    ..Pose3::default()
                },
                ..VehicleState::default()
            })
        }
        fn sensor_health(&mut self, _now_ns: u64) -> Result<SensorHealthSnapshot, Self::Error> {
            Ok(SensorHealthSnapshot::simulation_fresh())
        }
        fn sensor_requirements(&mut self) -> Result<SensorRequirements, Self::Error> {
            Ok(SensorRequirements::simulation())
        }
        fn safety_limits(&mut self) -> Result<SafetyLimits, Self::Error> {
            Ok(SafetyLimits::default())
        }
        fn apply_setpoint(&mut self, _setpoint: ControlSetpoint) -> Result<(), Self::Error> {
            if self.fail_apply {
                return Err(MockBackendError::Failed);
            }
            self.applied += 1;
            Ok(())
        }
        fn command_neutral(&mut self) -> Result<(), Self::Error> {
            self.neutral += 1;
            Ok(())
        }
        fn trigger_emergency_stop(&mut self, _sender_pid: u64) -> Result<(), Self::Error> {
            self.estops += 1;
            Ok(())
        }
        fn health_word(&mut self, _sender_pid: u64) -> Result<u64, Self::Error> {
            Ok(0xCAFE)
        }
        fn telemetry_ready(&mut self, _sender_pid: u64, _scalar: u64) -> Result<(), Self::Error> {
            self.telemetry += 1;
            Ok(())
        }
        fn device_command(&mut self, _sender_pid: u64, _scalar: u64) -> Result<(), Self::Error> {
            self.device_commands += 1;
            Ok(())
        }
    }

    fn service() -> AeraRobotService<2, 1> {
        AeraRobotService::new(PeerAllowlist::new([11]).unwrap(), 1_000_000).unwrap()
    }

    fn received(sender_pid: u64, envelope: BridgeEnvelope) -> ReceivedIpcMessage {
        ReceivedIpcMessage {
            sender_pid,
            args: envelope.encode().unwrap(),
        }
    }

    #[test]
    fn peer_allowlist_rejects_zero_and_duplicate_pids() {
        assert_eq!(PeerAllowlist::new([0]), Err(PeerPolicyError::ZeroPid));
        assert_eq!(
            PeerAllowlist::new([11, 11]),
            Err(PeerPolicyError::DuplicatePid)
        );
        assert!(PeerAllowlist::new([11, 12]).unwrap().allows(12));
    }

    #[test]
    fn service_rejects_unauthorized_peer_before_backend_or_transport() {
        let mut service = service();
        let mut transport = MockTransport::new();
        let mut backend = MockBackend::new();
        let message = received(
            999,
            BridgeEnvelope {
                message_type: IpcTypeCode::Request,
                opcode: BridgeOpcode::Ping,
                correlation_id: 1,
                scalar: 7,
            },
        );
        assert_eq!(
            service.handle(5, message, 10, &mut transport, &mut backend),
            Err(ServiceError::UnauthorizedSender)
        );
        assert_eq!(transport.count, 0);
        assert_eq!(backend.applied, 0);
    }

    #[test]
    fn service_ping_and_health_requests_return_correlated_responses() {
        let mut service = service();
        let mut transport = MockTransport::new();
        let mut backend = MockBackend::new();
        let ping = received(
            11,
            BridgeEnvelope {
                message_type: IpcTypeCode::Request,
                opcode: BridgeOpcode::Ping,
                correlation_id: 8,
                scalar: 0x1234,
            },
        );
        assert_eq!(
            service.handle(5, ping, 10, &mut transport, &mut backend),
            Ok(ServiceOutcome::PingReplied)
        );
        let response = BridgeEnvelope::decode(transport.messages[0].unwrap()).unwrap();
        assert_eq!(
            response,
            BridgeEnvelope {
                message_type: IpcTypeCode::Response,
                opcode: BridgeOpcode::Ping,
                correlation_id: 8,
                scalar: 0x1234
            }
        );
        let health = received(
            11,
            BridgeEnvelope {
                message_type: IpcTypeCode::Request,
                opcode: BridgeOpcode::GetHealth,
                correlation_id: 9,
                scalar: 0,
            },
        );
        assert_eq!(
            service.handle(5, health, 10, &mut transport, &mut backend),
            Ok(ServiceOutcome::HealthReplied)
        );
        let response = BridgeEnvelope::decode(transport.messages[1].unwrap()).unwrap();
        assert_eq!(response.scalar, 0xCAFE);
        assert_eq!(response.correlation_id, 9);
    }

    #[test]
    fn service_requires_manual_ack_and_safety_router_before_setpoint_apply() {
        let mut service = service();
        let mut transport = MockTransport::new();
        let mut backend = MockBackend::new();
        let command = SetpointWire {
            timestamp_ns: 2_000,
            mode: ControlMode::Velocity,
            position_m: Vec3::ZERO,
            velocity_m_s: Vec3::new(0.5, 0.0, 0.0),
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let fragments = command.encode_fragments(12).unwrap();
        for (i, fragment) in fragments.iter().enumerate() {
            let message = ReceivedIpcMessage {
                sender_pid: 11,
                args: *fragment,
            };
            let outcome = service
                .handle(5, message, 2_000 + i as u64, &mut transport, &mut backend)
                .unwrap();
            if i + 1 == fragments.len() {
                assert_eq!(
                    outcome,
                    ServiceOutcome::SetpointResponseSent(ServiceStatus::MotionInhibited)
                );
            } else {
                assert_eq!(outcome, ServiceOutcome::SetpointFragmentPending);
            }
        }
        assert_eq!(backend.applied, 0);
        service.acknowledge_stop(true, true).unwrap();
        let fragments = command.encode_fragments(13).unwrap();
        for (i, fragment) in fragments.iter().enumerate() {
            let message = ReceivedIpcMessage {
                sender_pid: 11,
                args: *fragment,
            };
            let outcome = service
                .handle(5, message, 3_000 + i as u64, &mut transport, &mut backend)
                .unwrap();
            if i + 1 == fragments.len() {
                assert_eq!(
                    outcome,
                    ServiceOutcome::SetpointResponseSent(ServiceStatus::Accepted)
                );
            }
        }
        assert_eq!(backend.applied, 1);
        let response = BridgeEnvelope::decode(transport.messages[1].unwrap()).unwrap();
        assert_eq!(response.opcode, BridgeOpcode::SubmitSetpoint);
        assert_eq!(response.correlation_id, 13);
        assert_eq!(response.scalar, ServiceStatus::Accepted as u64);
    }

    #[test]
    fn actuator_apply_failure_latches_stop_and_attempts_emergency_neutralization() {
        let mut service = service();
        service.acknowledge_stop(true, true).unwrap();
        let mut transport = MockTransport::new();
        let mut backend = MockBackend::new();
        backend.fail_apply = true;
        let command = SetpointWire {
            timestamp_ns: 1_000,
            mode: ControlMode::Velocity,
            position_m: Vec3::ZERO,
            velocity_m_s: Vec3::new(0.5, 0.0, 0.0),
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let fragments = command.encode_fragments(99).unwrap();
        let mut final_result = Ok(ServiceOutcome::SetpointFragmentPending);
        for (i, fragment) in fragments.iter().enumerate() {
            let message = ReceivedIpcMessage {
                sender_pid: 11,
                args: *fragment,
            };
            final_result =
                service.handle(5, message, 1_000 + i as u64, &mut transport, &mut backend);
        }
        assert_eq!(
            final_result,
            Err(ServiceError::Backend(MockBackendError::Failed))
        );
        assert!(service.stop_is_engaged());
        assert_eq!(backend.applied, 0);
        assert_eq!(backend.estops, 1);
        assert_eq!(backend.neutral, 1);
        assert_eq!(transport.count, 0);
    }

    #[test]
    fn service_timer_hook_expires_incomplete_fragment_groups() {
        let mut service = service();
        let mut transport = MockTransport::new();
        let mut backend = MockBackend::new();
        let setpoint = SetpointWire {
            timestamp_ns: 10,
            mode: ControlMode::Disarmed,
            position_m: Vec3::ZERO,
            velocity_m_s: Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let fragments = setpoint.encode_fragments(44).unwrap();
        let message = ReceivedIpcMessage {
            sender_pid: 11,
            args: fragments[0],
        };
        assert_eq!(
            service.handle(5, message, 10, &mut transport, &mut backend),
            Ok(ServiceOutcome::SetpointFragmentPending)
        );
        assert_eq!(service.expire_fragment_groups(1_000_010), Ok(1));
    }

    #[test]
    fn emergency_stop_notification_latches_and_calls_neutral_backend() {
        let mut service = service();
        let mut transport = MockTransport::new();
        let mut backend = MockBackend::new();
        let stop = received(
            11,
            BridgeEnvelope {
                message_type: IpcTypeCode::Notify,
                opcode: BridgeOpcode::EmergencyStop,
                correlation_id: 1,
                scalar: 1,
            },
        );
        assert_eq!(
            service.handle(5, stop, 10, &mut transport, &mut backend),
            Ok(ServiceOutcome::EmergencyStopHandled)
        );
        assert!(service.stop_is_engaged());
        assert_eq!(backend.estops, 1);
        assert_eq!(backend.neutral, 1);
        assert_eq!(transport.count, 0);
    }
}
