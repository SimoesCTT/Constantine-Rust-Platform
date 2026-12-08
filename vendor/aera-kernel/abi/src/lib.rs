#![no_std]

pub const ABI_VERSION: u64 = 4;
pub const ABI_MAGIC: u64 = 0x4145_5241_4142_4934;

#[repr(u64)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Syscall {
    Yield = 0,
    SendIpc = 1,
    RecvIpc = 2,
    SyncChipBuffer = 3,
    SubmitCopperChain = 4,
    TelemetryRead = 5,
    SpawnProcess = 6,
    Write = 7,
    Exit = 8,
    AllocateChipBuffer = 9,
    ReleaseChipBuffer = 10,
    CreateGpuSurface = 11,
    DestroyGpuSurface = 12,
    SleepTicks = 13,
    /// Blocking receive; retries atomically after an endpoint wakeup.
    RecvIpcWait = 14,
    /// Drain a bounded batch of input events using an InputDevice capability.
    ReadInputEvents = 15,
    /// Publish a broker-validated batch of complete input events to an IPC endpoint.
    PublishInputBatch = 16,
    /// Create an owner IPC endpoint capability (READ|WRITE|GRANT).
    CreateIpcEndpoint = 17,
    /// Delegate attenuated endpoint rights to a target process PID.
    DelegateIpcEndpoint = 18,
    /// Close an owner endpoint and revoke delegated descendants.
    CloseIpcEndpoint = 19,
}

#[repr(i64)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Errno {
    Ok = 0,
    Permission = -1,
    NoSuchProcess = -2,
    InvalidArgument = -3,
    WouldBlock = -4,
    OutOfMemory = -5,
    NotImplemented = -6,
    TooBig = -7,
    BadFileDescriptor = -9,
    Fault = -14,
    NoSys = -38,
}

#[repr(u64)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IpcType {
    Notify = 1,
    Request = 2,
    Response = 3,
    DeviceIo = 4,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReachCost {
    ZeroCopy,
    StagedCopy,
    Unreachable,
}

bitflags::bitflags! {
    #[repr(transparent)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct CapRights: u32 {
        const READ          = 1 << 0;
        const WRITE         = 1 << 1;
        const EXECUTE       = 1 << 2;
        const GRANT         = 1 << 3;
        const DEVICE_IO     = 1 << 4;
        const GRAPHICS_SUBMIT = 1 << 5;
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capability {
    pub cap_id: u64,
    pub rights: CapRights,
    pub owner_pid: u64,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct IpcMessage {
    pub sender_pid: u64,
    pub receiver_pid: u64,
    pub msg_type: IpcType,
    /// First payload word (legacy field name retained for ABI compatibility).
    pub arg1: u64,
    /// Second payload word (legacy field name retained for ABI compatibility).
    pub arg2: u64,
    /// Third payload word, used by fixed-width event messages.
    pub arg3: u64,
}

/// Stable user-to-kernel CopperList command wire format.
///
/// This is deliberately a plain C-layout record, not the kernel's Rust enum.
/// User processes pass an array of these records to SubmitCopperChain. All
/// handles remain opaque TheLevel handles; no address or device register is
/// part of this ABI.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CopperCommand {
    pub opcode: u32,
    pub reserved: u32,
    pub source: u64,
    pub destination: u64,
    pub source_offset: u64,
    pub destination_offset: u64,
    pub length: u64,
    pub value: u32,
    pub width: u32,
    pub height: u32,
    pub pitch: u32,
}

pub const COPPER_OP_NOP: u32 = 0;
pub const COPPER_OP_FILL: u32 = 1;
pub const COPPER_OP_COPY: u32 = 2;
pub const COPPER_OP_PRESENT: u32 = 3;
pub const COPPER_OP_PRESENT_SURFACE: u32 = 4;

impl CopperCommand {
    pub const fn nop() -> Self {
        Self {
            opcode: COPPER_OP_NOP,
            reserved: 0,
            source: 0,
            destination: 0,
            source_offset: 0,
            destination_offset: 0,
            length: 0,
            value: 0,
            width: 0,
            height: 0,
            pitch: 0,
        }
    }

    pub const fn fill(destination: u64, offset: u64, length: u64, value: u32) -> Self {
        Self {
            opcode: COPPER_OP_FILL,
            reserved: 0,
            source: 0,
            destination,
            source_offset: 0,
            destination_offset: offset,
            length,
            value,
            width: 0,
            height: 0,
            pitch: 0,
        }
    }

    pub const fn copy(
        source: u64,
        destination: u64,
        source_offset: u64,
        destination_offset: u64,
        length: u64,
    ) -> Self {
        Self {
            opcode: COPPER_OP_COPY,
            reserved: 0,
            source,
            destination,
            source_offset,
            destination_offset,
            length,
            value: 0,
            width: 0,
            height: 0,
            pitch: 0,
        }
    }

    pub const fn present(source: u64, width: u32, height: u32, pitch: u32) -> Self {
        Self {
            opcode: COPPER_OP_PRESENT,
            reserved: 0,
            source,
            destination: 0,
            source_offset: 0,
            destination_offset: 0,
            length: 0,
            value: 0,
            width,
            height,
            pitch,
        }
    }

    /// Present an already-created GPU surface by its process-owned TheLevel
    /// backing handle. The device resource ID remains kernel-private.
    pub const fn present_surface(backing_handle: u64) -> Self {
        Self {
            opcode: COPPER_OP_PRESENT_SURFACE,
            reserved: 0,
            source: backing_handle,
            destination: 0,
            source_offset: 0,
            destination_offset: 0,
            length: 0,
            value: 0,
            width: 0,
            height: 0,
            pitch: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{align_of, size_of};

    #[test]
    fn syscall_numbers_are_stable() {
        assert_eq!(ABI_VERSION, 4);
        assert_eq!(ABI_MAGIC, 0x4145_5241_4142_4934);
        assert_eq!(Syscall::Yield as u64, 0);
        assert_eq!(Syscall::SendIpc as u64, 1);
        assert_eq!(Syscall::RecvIpc as u64, 2);
        assert_eq!(Syscall::SyncChipBuffer as u64, 3);
        assert_eq!(Syscall::SubmitCopperChain as u64, 4);
        assert_eq!(Syscall::TelemetryRead as u64, 5);
        assert_eq!(Syscall::SpawnProcess as u64, 6);
        assert_eq!(Syscall::Write as u64, 7);
        assert_eq!(Syscall::Exit as u64, 8);
        assert_eq!(Syscall::AllocateChipBuffer as u64, 9);
        assert_eq!(Syscall::ReleaseChipBuffer as u64, 10);
        assert_eq!(Syscall::CreateGpuSurface as u64, 11);
        assert_eq!(Syscall::DestroyGpuSurface as u64, 12);
        assert_eq!(Syscall::SleepTicks as u64, 13);
        assert_eq!(Syscall::RecvIpcWait as u64, 14);
        assert_eq!(Syscall::CreateIpcEndpoint as u64, 17);
        assert_eq!(Syscall::DelegateIpcEndpoint as u64, 18);
        assert_eq!(Syscall::CloseIpcEndpoint as u64, 19);
        assert_eq!(Syscall::ReadInputEvents as u64, 15);
        assert_eq!(Syscall::PublishInputBatch as u64, 16);
        assert_eq!(IpcType::Notify as u64, 1);
        assert_eq!(IpcType::Request as u64, 2);
        assert_eq!(IpcType::Response as u64, 3);
        assert_eq!(IpcType::DeviceIo as u64, 4);
    }

    #[test]
    fn errno_values_are_stable() {
        assert_eq!(Errno::Permission as i64, -1);
        assert_eq!(Errno::NoSuchProcess as i64, -2);
        assert_eq!(Errno::InvalidArgument as i64, -3);
        assert_eq!(Errno::WouldBlock as i64, -4);
        assert_eq!(Errno::OutOfMemory as i64, -5);
        assert_eq!(Errno::NotImplemented as i64, -6);
        assert_eq!(Errno::TooBig as i64, -7);
        assert_eq!(Errno::BadFileDescriptor as i64, -9);
        assert_eq!(Errno::Fault as i64, -14);
        assert_eq!(Errno::NoSys as i64, -38);
    }

    #[test]
    fn shared_structure_layout_is_stable() {
        assert_eq!(size_of::<Capability>(), 24);
        assert_eq!(align_of::<Capability>(), 8);

        assert_eq!(size_of::<IpcMessage>(), 48);
        assert_eq!(align_of::<IpcMessage>(), 8);

        assert_eq!(size_of::<CopperCommand>(), 64);
        assert_eq!(size_of::<InputEvent>(), 24);
        assert_eq!(align_of::<InputEvent>(), 8);
        assert_eq!(align_of::<CopperCommand>(), 8);

        assert_eq!(size_of::<CapRights>(), 4);
        assert_eq!(CapRights::GRAPHICS_SUBMIT.bits(), 1 << 5);
        assert_eq!(size_of::<Syscall>(), 8);
        assert_eq!(size_of::<Errno>(), 8);
    }

    #[test]
    fn copper_command_constructors_use_stable_opcodes_and_zero_reserved_fields() {
        let fill = CopperCommand::fill(7, 4, 16, 0xAABB_CCDD);
        assert_eq!(fill.opcode, COPPER_OP_FILL);
        assert_eq!(fill.reserved, 0);
        assert_eq!(fill.destination, 7);
        assert_eq!(fill.destination_offset, 4);
        assert_eq!(fill.length, 16);

        let present = CopperCommand::present(9, 320, 240, 1280);
        assert_eq!(present.opcode, COPPER_OP_PRESENT);
        assert_eq!(present.source, 9);
        assert_eq!(
            (present.width, present.height, present.pitch),
            (320, 240, 1280)
        );

        let surface = CopperCommand::present_surface(0x1234);
        assert_eq!(surface.opcode, COPPER_OP_PRESENT_SURFACE);
        assert_eq!(surface.source, 0x1234);
        assert_eq!(surface.destination, 0);
        assert_eq!(surface.width | surface.height | surface.pitch, 0);
    }
}

/// Versioned Ring-3 input event record. All fields are fixed-width and the
/// reserved fields must be zero. `sequence` orders records as delivered by the
/// broker syscall; it does not claim a hardware timestamp across IRQ sources.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct InputEvent {
    pub sequence: u64,
    /// 1 = keyboard, 2 = mouse.
    pub source: u8,
    /// 1 = key transition, 2 = pointer packet.
    pub kind: u8,
    /// Bit 0 = pressed for keyboard events.
    pub flags: u8,
    pub modifiers: u8,
    pub buttons: u8,
    pub reserved0: u8,
    pub keycode: u16,
    pub ascii: u8,
    pub reserved1: u8,
    pub dx: i16,
    pub dy: i16,
}

pub const INPUT_SOURCE_KEYBOARD: u8 = 1;
pub const INPUT_SOURCE_MOUSE: u8 = 2;
pub const INPUT_EVENT_KEY: u8 = 1;
pub const INPUT_EVENT_POINTER: u8 = 2;

/// Arguments passed to a system call.
///
/// Register order: RDI, RSI, RDX, R10, R8, R9.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SyscallArgs {
    pub arg0: u64,
    pub arg1: u64,
    pub arg2: u64,
    pub arg3: u64,
    pub arg4: u64,
    pub arg5: u64,
}

/// Signed system-call result.
///
/// Non-negative values indicate success.
/// Negative values contain the corresponding Errno value.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyscallResult(pub i64);

impl SyscallResult {
    pub const fn success(value: i64) -> Self {
        Self(value)
    }

    pub const fn from_errno(errno: Errno) -> Self {
        Self(errno as i64)
    }

    pub const fn is_error(self) -> bool {
        self.0 < 0
    }

    pub const fn value(self) -> i64 {
        self.0
    }

    pub const fn raw(self) -> u64 {
        self.0 as u64
    }
}

#[cfg(test)]
mod syscall_contract_tests {
    use super::*;
    use core::mem::{align_of, size_of};

    #[test]
    fn syscall_argument_layout_is_stable() {
        assert_eq!(size_of::<SyscallArgs>(), 48);
        assert_eq!(align_of::<SyscallArgs>(), 8);
    }

    #[test]
    fn syscall_result_encoding_is_stable() {
        let success = SyscallResult::success(18);
        assert_eq!(success.value(), 18);
        assert!(!success.is_error());

        let failure = SyscallResult::from_errno(Errno::Fault);
        assert_eq!(failure.value(), -14);
        assert!(failure.is_error());
        assert_eq!(failure.raw(), (-14i64) as u64);

        assert_eq!(size_of::<SyscallResult>(), 8);
        assert_eq!(align_of::<SyscallResult>(), 8);
    }
}

/// Ring-3 convenience wrappers for Aera's int 0x80 ABI.
///
/// These functions must only be called from a user-mode process.
pub mod user_syscalls {
    use super::{CapRights, CopperCommand, IpcMessage, IpcType, Syscall, SyscallResult};

    /// Invoke a one-argument syscall.
    ///
    /// # Safety
    /// Must execute in a valid Aera user process with the int 0x80
    /// syscall gate and current process context established.
    #[inline]
    unsafe fn invoke_one(number: Syscall, argument: u64) -> SyscallResult {
        let result: u64;

        core::arch::asm!(
            "int 0x80",
            inlateout("rax") number as u64 => result,
            in("rdi") argument,
            lateout("rcx") _,
            lateout("r11") _,
        );

        SyscallResult(result as i64)
    }

    /// Send a fixed-size message through a process-owned IPC endpoint.
    /// The kernel stamps the sender PID; it is never supplied by the caller.
    ///
    /// # Safety
    /// Call only from a valid Aera user process holding WRITE authority.
    #[inline]
    pub unsafe fn send_ipc(
        endpoint: u64,
        message_type: IpcType,
        arg0: u64,
        arg1: u64,
    ) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::SendIpc as u64 => result,
            in("rdi") endpoint,
            in("rsi") message_type as u64,
            in("rdx") arg0,
            in("r10") arg1,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Receive one message without blocking. An empty endpoint returns
    /// `Errno::WouldBlock`; the kernel validates the full writable output range
    /// before removing a message from the queue.
    ///
    /// # Safety
    /// `output` must point to writable memory in the current Aera user address
    /// space. The kernel independently validates that range before copying.
    #[inline]
    pub unsafe fn recv_ipc(endpoint: u64, output: *mut IpcMessage) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::RecvIpc as u64 => result,
            in("rdi") endpoint,
            in("rsi") output as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Receive one message, sleeping the caller until a sender publishes one
    /// or the endpoint is closed. Unlike `recv_ipc`, this call does not return
    /// `WouldBlock` for an empty queue.
    ///
    /// # Safety
    /// `output` must point to writable memory in the current Aera user address
    /// space. The kernel validates the complete range before parking and again
    /// when the syscall is retried after wakeup.
    #[inline]
    pub unsafe fn recv_ipc_wait(endpoint: u64, output: *mut IpcMessage) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::RecvIpcWait as u64 => result,
            in("rdi") endpoint,
            in("rsi") output as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Spawn a process from a static ELF64 image in the caller's readable
    /// memory. Kernel bounds the image size and validates the full input range.
    /// Returns the new PID or a negative Errno.
    ///
    /// # Safety
    /// `image` must point to `image_len` readable bytes in the current Aera user
    /// address space; the kernel independently validates the address range.
    #[inline]
    pub unsafe fn spawn_process(image: *const u8, image_len: usize) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::SpawnProcess as u64 => result,
            in("rdi") image as u64,
            in("rsi") image_len as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Create a bidirectional IPC endpoint owned by the current process.
    /// Returns the opaque capability handle or a negative Errno.
    ///
    /// # Safety
    /// Invoke only from an Aera user process.
    #[inline]
    pub unsafe fn create_ipc_endpoint() -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::CreateIpcEndpoint as u64 => result,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Delegate a subset of endpoint rights to `recipient_pid`. Kernel-side
    /// attenuation is authoritative; rights may not exceed source capability.
    /// Returns the recipient's opaque handle or a negative Errno.
    ///
    /// # Safety
    /// Invoke only from an Aera user process holding GRANT on `endpoint`.
    #[inline]
    pub unsafe fn delegate_ipc_endpoint(
        endpoint: u64,
        recipient_pid: u64,
        rights: CapRights,
    ) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::DelegateIpcEndpoint as u64 => result,
            in("rdi") endpoint,
            in("rsi") recipient_pid,
            in("rdx") rights.bits() as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Close an endpoint. Only its creator can close it; delegated handles
    /// become invalid through capability-tree revocation.
    ///
    /// # Safety
    /// Invoke only from an Aera user process owning the endpoint.
    #[inline]
    pub unsafe fn close_ipc_endpoint(endpoint: u64) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::CloseIpcEndpoint as u64 => result,
            in("rdi") endpoint,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Read up to `capacity` input records through a process-bound InputDevice capability.
    /// Returns the number of records copied, or a negative Errno value.
    ///
    /// # Safety
    /// `output` must point to writable memory in the current user address space.
    #[inline]
    pub unsafe fn read_input_events(
        capability: u64,
        output: *mut super::InputEvent,
        capacity: usize,
    ) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::ReadInputEvents as u64 => result,
            in("rdi") capability,
            in("rsi") output as u64,
            in("rdx") capacity as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Allocate a zeroed, page-backed TheLevel buffer.
    ///
    /// Returns a positive opaque 64-bit handle on success.
    ///
    /// # Safety
    /// Call only from a valid Aera user process.
    #[inline]
    pub unsafe fn allocate_chip_buffer(byte_len: u64) -> SyscallResult {
        invoke_one(Syscall::AllocateChipBuffer, byte_len)
    }

    /// Release a buffer owned by the calling process.
    ///
    /// # Safety
    /// Call only from a valid Aera user process.
    #[inline]
    pub unsafe fn release_chip_buffer(handle: u64) -> SyscallResult {
        invoke_one(Syscall::ReleaseChipBuffer, handle)
    }

    /// Create a process-owned GPU surface and return its TheLevel backing handle.
    #[inline]
    pub unsafe fn create_gpu_surface(width: u32, height: u32) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::CreateGpuSurface as u64 => result,
            in("rdi") width as u64,
            in("rsi") height as u64,
            lateout("rcx") _, lateout("r11") _,
        );
        SyscallResult(result as i64)
    }

    /// Destroy a GPU surface by its process-owned TheLevel backing handle.
    #[inline]
    pub unsafe fn destroy_gpu_surface(backing_handle: u64) -> SyscallResult {
        invoke_one(Syscall::DestroyGpuSurface, backing_handle)
    }

    /// Publish CPU writes to a TheLevel buffer before CopperList submission.
    /// On the current x86-64 coherent-memory path this is an ordering barrier,
    /// not a user-controlled DMA mapping operation.
    #[inline]
    pub unsafe fn sync_chip_buffer(handle: u64) -> SyscallResult {
        invoke_one(Syscall::SyncChipBuffer, handle)
    }

    /// Submit a user-owned CopperList command array. The kernel copies and
    /// validates every record before execution. The returned fence is already
    /// complete because this initial ABI uses synchronous queue completion.
    #[inline]
    pub unsafe fn submit_copper_chain(commands: &[CopperCommand]) -> SyscallResult {
        let result: u64;
        core::arch::asm!(
            "int 0x80",
            inlateout("rax") Syscall::SubmitCopperChain as u64 => result,
            in("rdi") commands.as_ptr() as u64,
            in("rsi") commands.len() as u64,
            lateout("rcx") _,
            lateout("r11") _,
        );
        SyscallResult(result as i64)
    }
}
