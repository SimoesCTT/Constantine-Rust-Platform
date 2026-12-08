#![no_std]
//! Native x86_64 AERA `int 0x80` IPC syscall adapter.
//!
//! The syscall numbers and register mapping mirror the inspected AERA kernel
//! snapshot. This is an ABI-specific binding, not a Linux syscall wrapper.

#[cfg(not(target_arch = "x86_64"))]
compile_error!("constantine-aera-syscall currently supports x86_64 only");

use constantine_aera_bridge::{IpcArgs, IpcTransport, IpcTypeCode, ReceivedIpcMessage};

pub const AERA_INT80_VECTOR: u8 = 0x80;
pub const SYS_SEND_IPC: u64 = 1;
pub const SYS_RECV_IPC: u64 = 2;
pub const SYS_RECV_IPC_WAIT: u64 = 14;
pub const SYS_SPAWN_PROCESS: u64 = 6;
pub const SYS_CREATE_IPC_ENDPOINT: u64 = 17;
pub const SYS_DELEGATE_IPC_ENDPOINT: u64 = 18;
pub const SYS_CLOSE_IPC_ENDPOINT: u64 = 19;

/// Plain C-layout receive record matching the supplied AERA ABI snapshot.
/// Enum fields are represented as raw u64 so invalid message types are handled
/// by a checked conversion rather than creating an invalid Rust enum value.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RawIpcMessage {
    pub sender_pid: u64,
    pub receiver_pid: u64,
    pub message_type: u64,
    pub arg1: u64,
    pub arg2: u64,
    pub arg3: u64,
}

impl RawIpcMessage {
    pub fn into_bridge_message(self) -> Result<ReceivedIpcMessage, SyscallError> {
        let message_type = IpcTypeCode::from_raw(self.message_type)
            .map_err(|_| SyscallError::InvalidMessageType)?;
        Ok(ReceivedIpcMessage {
            sender_pid: self.sender_pid,
            args: IpcArgs {
                message_type,
                arg0: self.arg1,
                arg1: self.arg2,
                arg2: self.arg3,
            },
        })
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SyscallError {
    KernelErrno(i64),
    InvalidMessageType,
}

/// Spawn a child process from a bounded, static ELF64 image already resident in
/// the caller's readable user memory. Returns PID or a negative kernel errno.
///
/// # Safety
/// `image` must address `image_len` readable bytes in the current AERA process.
#[inline]
pub unsafe fn spawn_process(image: *const u8, image_len: usize) -> i64 {
    let result: u64;
    unsafe {
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") SYS_SPAWN_PROCESS => result,
            in("rdi") image as u64,
            in("rsi") image_len as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
    }
    result as i64
}

/// Create an owner endpoint capability (READ|WRITE|GRANT).
///
/// # Safety
/// Call only from an AERA user process.
#[inline]
pub unsafe fn create_ipc_endpoint() -> i64 {
    let result: u64;
    unsafe {
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") SYS_CREATE_IPC_ENDPOINT => result,
            lateout("rcx") _,
            lateout("r11") _,
        );
    }
    result as i64
}

/// Delegate attenuated rights for an endpoint to a target PID. `rights` is
/// the ABI bitmask (READ=1, WRITE=2, GRANT=8); kernel enforcement is final.
///
/// # Safety
/// Caller must own a GRANT-capable endpoint and target PID must be intended.
#[inline]
pub unsafe fn delegate_ipc_endpoint(endpoint: u64, recipient_pid: u64, rights: u32) -> i64 {
    let result: u64;
    unsafe {
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") SYS_DELEGATE_IPC_ENDPOINT => result,
            in("rdi") endpoint,
            in("rsi") recipient_pid,
            in("rdx") rights as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
    }
    result as i64
}

/// Close an owner endpoint, revoking delegated descendants.
///
/// # Safety
/// Caller must be the endpoint's owner process.
#[inline]
pub unsafe fn close_ipc_endpoint(endpoint: u64) -> i64 {
    let result: u64;
    unsafe {
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") SYS_CLOSE_IPC_ENDPOINT => result,
            in("rdi") endpoint,
            lateout("rcx") _,
            lateout("r11") _,
        );
    }
    result as i64
}

/// Send an IPC message using AERA's native two-payload-word SendIpc syscall.
/// A negative return value is the kernel's ABI errno result.
#[inline]
pub fn send_ipc(endpoint: u64, message_type: u64, payload0: u64, payload1: u64) -> i64 {
    let result: u64;
    unsafe {
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") SYS_SEND_IPC => result,
            in("rdi") endpoint,
            in("rsi") message_type,
            in("rdx") payload0,
            in("r10") payload1,
            lateout("rcx") _,
            lateout("r11") _,
        );
    }
    result as i64
}

/// Receive one IPC message into caller-owned writable memory.
///
/// # Safety
/// `output` must be non-null, aligned for `RawIpcMessage`, and writable for the
/// full record. The kernel performs user-range validation, but this wrapper
/// must uphold Rust's pointer preconditions at the call site.
#[inline]
pub unsafe fn recv_ipc(endpoint: u64, output: *mut RawIpcMessage) -> i64 {
    let result: u64;
    unsafe {
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") SYS_RECV_IPC => result,
            in("rdi") endpoint,
            in("rsi") output as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
    }
    result as i64
}

/// Blocking counterpart to `recv_ipc`; it follows the kernel's wait-and-retry
/// syscall number 14 and has the same pointer requirements.
///
/// # Safety
/// `output` must be non-null, aligned for `RawIpcMessage`, and writable for the
/// full record.
#[inline]
pub unsafe fn recv_ipc_wait(endpoint: u64, output: *mut RawIpcMessage) -> i64 {
    let result: u64;
    unsafe {
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") SYS_RECV_IPC_WAIT => result,
            in("rdi") endpoint,
            in("rsi") output as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
    }
    result as i64
}

/// Blocking/nonblocking receive convenience that maps kernel errno and raw
/// ABI message type into Constantine's checked bridge message.
///
/// # Safety
/// `output` must be non-null, aligned, and writable/readable for one complete
/// `RawIpcMessage` for the duration of the syscall.
pub unsafe fn recv_bridge(
    endpoint: u64,
    output: *mut RawIpcMessage,
) -> Result<ReceivedIpcMessage, SyscallError> {
    let status = unsafe { recv_ipc(endpoint, output) };
    if status < 0 {
        return Err(SyscallError::KernelErrno(status));
    }
    let raw = unsafe { output.read_unaligned() };
    raw.into_bridge_message()
}

/// Blocking counterpart to `recv_bridge`.
///
/// # Safety
/// `output` must be non-null, aligned, and writable/readable for one complete
/// `RawIpcMessage` for the duration of the syscall.
pub unsafe fn recv_bridge_wait(
    endpoint: u64,
    output: *mut RawIpcMessage,
) -> Result<ReceivedIpcMessage, SyscallError> {
    let status = unsafe { recv_ipc_wait(endpoint, output) };
    if status < 0 {
        return Err(SyscallError::KernelErrno(status));
    }
    let raw = unsafe { output.read_unaligned() };
    raw.into_bridge_message()
}

/// Adapter used by Constantine's typed-fragment sender. It reports negative
/// AERA syscall results without translating away the kernel errno value.
pub struct AeraIpcTransport;

impl IpcTransport for AeraIpcTransport {
    type Error = SyscallError;

    fn send(
        &mut self,
        endpoint: u64,
        message_type: IpcTypeCode,
        header_word: u64,
        payload_word: u64,
    ) -> Result<(), Self::Error> {
        let result = send_ipc(endpoint, message_type as u64, header_word, payload_word);
        if result < 0 {
            Err(SyscallError::KernelErrno(result))
        } else {
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use constantine_aera_bridge::{BridgeEnvelope, BridgeOpcode};

    #[test]
    fn raw_receive_record_matches_c_abi_size_and_alignment() {
        assert_eq!(core::mem::size_of::<RawIpcMessage>(), 48);
        assert_eq!(core::mem::align_of::<RawIpcMessage>(), 8);
    }

    #[test]
    fn raw_aera_receive_record_decodes_checked_type_and_sender() {
        let envelope = BridgeEnvelope {
            message_type: IpcTypeCode::Request,
            opcode: BridgeOpcode::Ping,
            correlation_id: 17,
            scalar: 0xA5,
        }
        .encode()
        .unwrap();
        let raw = RawIpcMessage {
            sender_pid: 99,
            receiver_pid: 100,
            message_type: 2,
            arg1: envelope.arg0,
            arg2: envelope.arg1,
            arg3: envelope.arg2,
        };
        let bridge = raw.into_bridge_message().unwrap();
        assert_eq!(bridge.sender_pid, 99);
        assert_eq!(
            bridge.decode_for_sender(99),
            Ok(BridgeEnvelope {
                message_type: IpcTypeCode::Request,
                opcode: BridgeOpcode::Ping,
                correlation_id: 17,
                scalar: 0xA5
            })
        );
    }

    #[test]
    fn raw_aera_receive_record_rejects_unknown_type_code() {
        let raw = RawIpcMessage {
            sender_pid: 1,
            receiver_pid: 2,
            message_type: 99,
            arg1: 0,
            arg2: 0,
            arg3: 0,
        };
        assert_eq!(
            raw.into_bridge_message(),
            Err(SyscallError::InvalidMessageType)
        );
    }
}
