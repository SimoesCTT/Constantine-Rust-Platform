use core::{
    arch::asm,
    sync::atomic::{AtomicU64, AtomicUsize, Ordering},
};

use crate::{
    address_space::{AddressSpace, UserPageFlags},
    hhdm, kprintln,
};

const USER_CODE_ADDRESS: u64 = 0x0040_0000;
const USER_STACK_PAGE: u64 = 0x0080_1000;
const USER_STACK_TOP: u64 = 0x0080_2000;
const INPUT_BROKER_ENTRY: u64 = USER_CODE_ADDRESS + 0x900;
const INPUT_BROKER_DATA_PAGE: u64 = 0x0040_4000;
const SYS_YIELD_NUMBER: u32 = abi::Syscall::Yield as u32;
const SYS_SLEEP_TICKS_NUMBER: u32 = abi::Syscall::SleepTicks as u32;
const INPUT_CLIENT_DATA_PAGE: u64 = 0x0040_4000;
static INPUT_BROKER_PID: AtomicU64 = AtomicU64::new(0);
static INPUT_BROKER_RESTARTS: AtomicU64 = AtomicU64::new(0);
static INPUT_CLIENT_PIDS: [AtomicU64; 2] = [AtomicU64::new(0), AtomicU64::new(0)];
static INPUT_CLIENT_DATA: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];

// Syscall validation, a timed sleep/wakeup probe, cooperative yield, and managed exit.
// 1. SYS_WRITE(fd=1, message, 18)
// 2. Unknown syscall: ENOSYS
// 3. SYS_WRITE(fd=9, message, 18): EBADF
// 4. SYS_WRITE(fd=1, unmapped, 18): EFAULT
const USER_CODE: &[u8] = &[
    // Distinct XMM0/x87 marker; test across timed sleep, preemption, and Yield.
    0xBF, 0x22, 0x22, 0x22, 0x22, 0xBE, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x31, 0x02, 0x00, 0x00, 0xB8,
    0x0D, 0x00, 0x00, 0x00, 0xBF, 0x0A, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x74, 0x02,
    0x0F, 0x0B, 0xB9, 0xFF, 0xFF, 0xFF, 0x03, 0xF3, 0x90, 0xFF, 0xC9, 0x75, 0xFA, 0xBF, 0x22, 0x22,
    0x22, 0x22, 0xBE, 0x00, 0x00, 0x00, 0x00, 0x48, 0xB8, 0x60, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xFF, 0xD0, 0xB8, 0x07, 0x00, 0x00, 0x00, 0xBF, 0x01, 0x00, 0x00, 0x00, 0xBE, 0x00, 0x01,
    0x40, 0x00, 0xBA, 0x2A, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xB8, 0x00, 0x00, 0x00, 0x00, 0xCD, 0x80,
    0xBF, 0x22, 0x22, 0x22, 0x22, 0xBE, 0x00, 0x00, 0x00, 0x00, 0x48, 0xB8, 0x60, 0x02, 0x40, 0x00,
    0x00, 0x00, 0x00, 0x00, 0xFF, 0xD0, 0xB8, 0xEF, 0xBE, 0xAD, 0xDE, 0xCD, 0x80, 0xB8, 0x07, 0x00,
    0x00, 0x00, 0xBF, 0x09, 0x00, 0x00, 0x00, 0xBE, 0x00, 0x01, 0x40, 0x00, 0xBA, 0x12, 0x00, 0x00,
    0x00, 0xCD, 0x80, 0xB8, 0x07, 0x00, 0x00, 0x00, 0xBF, 0x01, 0x00, 0x00, 0x00, 0xBE, 0x00, 0x00,
    0x00, 0x90, 0xBA, 0x12, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xB8, 0x09, 0x00, 0x00, 0x00, 0xBF, 0x00,
    0x10, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x89, 0x44, 0x24, 0xF8, 0xB8, 0x0A, 0x00, 0x00, 0x00, 0x48,
    0x8B, 0x7C, 0x24, 0xF8, 0xCD, 0x80, 0xB8, 0x0A, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x7C, 0x24, 0xF8,
    0xCD, 0x80, 0xB8, 0x09, 0x00, 0x00, 0x00, 0xBF, 0x00, 0x10, 0x00, 0x00, 0xCD, 0x80, 0x48, 0xB8,
    0x00, 0x03, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xE0,
];

// Ring-3 D31 IPC contract probe. The endpoint capability and current PID are
// installed in read-only code-page data by the kernel before process launch.
// The routine tests empty receive, send, invalid copy-out preservation, and a
// successful receive with kernel-stamped sender/receiver identity.
const IPC_TEST_CODE: &[u8] = &[
    0x48, 0x8B, 0x3C, 0x25, 0x20, 0x02, 0x40, 0x00, 0x48, 0x8D, 0x74, 0x24, 0xC0, 0xB8, 0x02, 0x00,
    0x00, 0x00, 0xCD, 0x80, 0x48, 0x83, 0xF8, 0xFC, 0x0F, 0x85, 0xC8, 0x00, 0x00, 0x00, 0x48, 0x8B,
    0x3C, 0x25, 0x20, 0x02, 0x40, 0x00, 0xBE, 0x02, 0x00, 0x00, 0x00, 0x49, 0xB8, 0xEF, 0xBE, 0xAD,
    0xDE, 0x00, 0x00, 0x00, 0x00, 0x48, 0xBA, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x49,
    0xBA, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0xB8, 0x01, 0x00, 0x00, 0x00, 0xCD, 0x80,
    0x48, 0x85, 0xC0, 0x0F, 0x85, 0x8D, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x3C, 0x25, 0x20, 0x02, 0x40,
    0x00, 0xBE, 0x20, 0x02, 0x40, 0x00, 0xB8, 0x02, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x83, 0xF8,
    0xF2, 0x75, 0x73, 0x48, 0x8B, 0x3C, 0x25, 0x20, 0x02, 0x40, 0x00, 0x48, 0x8D, 0x74, 0x24, 0xC0,
    0xB8, 0x02, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x75, 0x5A, 0x48, 0x8B, 0x44, 0x24,
    0xC0, 0x48, 0x3B, 0x04, 0x25, 0x28, 0x02, 0x40, 0x00, 0x75, 0x4B, 0x48, 0x8B, 0x44, 0x24, 0xC8,
    0x48, 0x3B, 0x04, 0x25, 0x28, 0x02, 0x40, 0x00, 0x75, 0x3C, 0x48, 0x83, 0x7C, 0x24, 0xD0, 0x02,
    0x75, 0x34, 0x48, 0x8B, 0x44, 0x24, 0xD8, 0x48, 0xBA, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22,
    0x11, 0x48, 0x39, 0xD0, 0x75, 0x20, 0x48, 0x8B, 0x44, 0x24, 0xE0, 0x48, 0xBA, 0x11, 0x22, 0x33,
    0x44, 0x55, 0x66, 0x77, 0x88, 0x48, 0x39, 0xD0, 0x75, 0x0C, 0x48, 0xB8, 0x00, 0x08, 0x40, 0x00,
    0x00, 0x00, 0x00, 0x00, 0xFF, 0xE0, 0x0F, 0x0B,
];

// D34 blocking IPC probe. The kernel timer test hook publishes a message
// only after this process is actually parked in RecvIpcWait.
const BLOCKING_IPC_TEST_CODE: &[u8] = &[
    0x48, 0x8B, 0x3C, 0x25, 0x20, 0x02, 0x40, 0x00, 0x48, 0x8D, 0x74, 0x24, 0xC0, 0xB8, 0x0E, 0x00,
    0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x75, 0x5A, 0x48, 0x8B, 0x44, 0x24, 0xC0, 0x48, 0x3B,
    0x04, 0x25, 0x28, 0x02, 0x40, 0x00, 0x75, 0x4B, 0x48, 0x8B, 0x44, 0x24, 0xC8, 0x48, 0x3B, 0x04,
    0x25, 0x28, 0x02, 0x40, 0x00, 0x75, 0x3C, 0x48, 0x83, 0x7C, 0x24, 0xD0, 0x01, 0x75, 0x34, 0x48,
    0x8B, 0x44, 0x24, 0xD8, 0x48, 0xBA, 0x88, 0x77, 0xAA, 0x55, 0xCE, 0x11, 0x4A, 0xD3, 0x48, 0x39,
    0xD0, 0x75, 0x20, 0x48, 0x8B, 0x44, 0x24, 0xE0, 0x48, 0xBA, 0x99, 0x88, 0xBB, 0x66, 0xDF, 0x22,
    0x4B, 0xD3, 0x48, 0x39, 0xD0, 0x75, 0x0C, 0x48, 0xB8, 0x00, 0x04, 0x40, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xFF, 0xE0, 0x0F, 0x0B,
];

const FPU_TEST_ROUTINES: &[u8] = &[
    0x66, 0x0F, 0x6E, 0xC7, 0x66, 0x0F, 0x70, 0xC0, 0x00, 0x85, 0xF6, 0x74, 0x03, 0xD9, 0xE8, 0xC3,
    0xD9, 0xEE, 0xC3, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90,
    0x66, 0x0F, 0x6E, 0xD7, 0x66, 0x0F, 0x70, 0xD2, 0x00, 0x66, 0x0F, 0x76, 0xD0, 0x66, 0x0F, 0xD7,
    0xC2, 0x3D, 0xFF, 0xFF, 0x00, 0x00, 0x75, 0x23, 0xDD, 0x54, 0x24, 0xF8, 0x85, 0xF6, 0x74, 0x12,
    0x48, 0xB8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F, 0x48, 0x39, 0x44, 0x24, 0xF8, 0x75,
    0x0A, 0xC3, 0x48, 0x83, 0x7C, 0x24, 0xF8, 0x00, 0x75, 0x01, 0xC3, 0x0F, 0x0B,
];

// The first broker deliberately exits after one successful publish batch.
// Its replacement uses the same Ring-3 ABI but remains resident. The process
// exit path recreates the endpoint and rebinds every still-live client.
const INPUT_BROKER_ONCE_CODE: &[u8] = &[
    0xBF, 0x01, 0x00, 0x00, 0x00, 0xBE, 0x00, 0x0A, 0x40, 0x00, 0xBA, 0x11, 0x00, 0x00, 0x00, 0xB8,
    0x07, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x31, 0xDB, 0x48, 0x8B, 0x3C, 0x25, 0x20, 0x02, 0x40, 0x00,
    0xBE, 0x20, 0x40, 0x40, 0x00, 0xBA, 0x20, 0x00, 0x00, 0x00, 0xB8, 0x0F, 0x00, 0x00, 0x00, 0xCD,
    0x80, 0x48, 0x85, 0xC0, 0x7E, 0x2C, 0x48, 0x89, 0xC2, 0x48, 0x8B, 0x3C, 0x25, 0x28, 0x02, 0x40,
    0x00, 0xBE, 0x20, 0x40, 0x40, 0x00, 0xB8, 0x10, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0,
    0x78, 0x07, 0xFF, 0xC3, 0x83, 0xFB, 0x01, 0x72, 0xBF, 0xB8, 0x08, 0x00, 0x00, 0x00, 0xCD, 0x80,
    0x0F, 0x0B, 0xB8, 0x0D, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xEB, 0xAD,
];
const INPUT_BROKER_REPLACEMENT_CODE: &[u8] = &[
    0xBF, 0x01, 0x00, 0x00, 0x00, 0xBE, 0x00, 0x0A, 0x40, 0x00, 0xBA, 0x11, 0x00, 0x00, 0x00, 0xB8,
    0x07, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x8B, 0x3C, 0x25, 0x20, 0x02, 0x40, 0x00, 0xBE, 0x20,
    0x40, 0x40, 0x00, 0xBA, 0x20, 0x00, 0x00, 0x00, 0xB8, 0x0F, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48,
    0x85, 0xC0, 0x7E, 0x19, 0x48, 0x89, 0xC2, 0x48, 0x8B, 0x3C, 0x25, 0x28, 0x02, 0x40, 0x00, 0xBE,
    0x20, 0x40, 0x40, 0x00, 0xB8, 0x10, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xEB, 0xC9, 0xB8, 0x0D, 0x00,
    0x00, 0x00, 0xCD, 0x80, 0xEB, 0xC0,
];
const INPUT_CLIENT_CODE_A: &[u8] = &[
    0x31, 0xDB, 0x48, 0x8B, 0x3C, 0x25, 0x00, 0x40, 0x40, 0x00, 0x48, 0x8D, 0x74, 0x24, 0xC0, 0xB8,
    0x0E, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x78, 0xE7, 0xBF, 0x01, 0x00, 0x00, 0x00,
    0xBE, 0x20, 0x0A, 0x40, 0x00, 0xBA, 0x18, 0x00, 0x00, 0x00, 0xB8, 0x07, 0x00, 0x00, 0x00, 0xCD,
    0x80, 0xFF, 0xC3, 0x83, 0xFB, 0x03, 0x72, 0xCA, 0xB8, 0x08, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x0F,
    0x0B,
];
const INPUT_CLIENT_CODE_B: &[u8] = &[
    0x31, 0xDB, 0x48, 0x8B, 0x3C, 0x25, 0x00, 0x40, 0x40, 0x00, 0x48, 0x8D, 0x74, 0x24, 0xC0, 0xB8,
    0x0E, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x78, 0xE7, 0xBF, 0x01, 0x00, 0x00, 0x00,
    0xBE, 0x20, 0x0A, 0x40, 0x00, 0xBA, 0x18, 0x00, 0x00, 0x00, 0xB8, 0x07, 0x00, 0x00, 0x00, 0xCD,
    0x80, 0xFF, 0xC3, 0x83, 0xFB, 0x06, 0x72, 0xCA, 0xB8, 0x08, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x0F,
    0x0B,
];
const INPUT_BROKER_READY: &[u8] = b"AERA INPUT READY\n";
const INPUT_BROKER_EVENT: &[u8] = b"AERA INPUT EVENT\n";
const INPUT_CLIENT_EVENT: &[u8] = b"AERA INPUT CLIENT EVENT\n";
const INPUT_CLIENT2_EVENT: &[u8] = b"AERA INPUT CLIENT B EVT\n";

const USER_MESSAGE: &[u8] = b"AERA ABI write OK\nCPU extended-state PASS\n";

fn graphics_code_contains(pattern: &[u8]) -> bool {
    !pattern.is_empty()
        && GRAPHICS_TEST_CODE
            .windows(pattern.len())
            .any(|window| window == pattern)
}

/// Guard the hand-assembled Ring-3 program against display-mode drift and
/// ensure the managed-surface ABI exercise remains part of the executed path.
fn graphics_test_code_self_test() -> Result<(), &'static str> {
    const REQUIRED: [&[u8]; 9] = [
        &[0xBF, 0x00, 0xA0, 0x0F, 0x00], // 1,024,000-byte staging allocation
        &[0x48, 0xC7, 0x44, 0x24, 0xA8, 0x00, 0xA0, 0x0F, 0x00], // Fill length
        &[0xC7, 0x44, 0x24, 0xF4, 0x80, 0x02, 0x00, 0x00], // width 640
        &[0xC7, 0x44, 0x24, 0xF8, 0x90, 0x01, 0x00, 0x00], // height 400
        &[0xC7, 0x44, 0x24, 0xFC, 0x00, 0x0A, 0x00, 0x00], // pitch 2560
        &[0x48, 0xC7, 0x44, 0x24, 0xA8, 0xFC, 0x9F, 0x0F, 0x00], // Copy length
        &[0xB8, 0x0B, 0x00, 0x00, 0x00], // CreateGpuSurface
        &[0xB8, 0x0C, 0x00, 0x00, 0x00], // DestroyGpuSurface
        &[0xC7, 0x44, 0x24, 0x80, 0x04, 0x00, 0x00, 0x00], // PresentSurface opcode
    ];
    if REQUIRED
        .iter()
        .any(|pattern| !graphics_code_contains(pattern))
    {
        return Err("Ring-3 graphics bytecode no longer matches the 640x400 and managed-surface ABI contract");
    }
    if GRAPHICS_TEST_CODE.get(0x1D0..0x1D5) != Some(&[0xE9, 0x2B, 0x00, 0x00, 0x00])
        || GRAPHICS_TEST_CODE.get(0x1E4..0x1E9) != Some(&[0xE9, 0x17, 0x00, 0x00, 0x00])
    {
        return Err("Ring-3 graphics bytecode does not reach the managed-surface test");
    }
    Ok(())
}

// Relocation-free x86-64 Ring-3 graphics test copied to user VA 0x400400.
// It exercises a 640x400 staging buffer, malformed/foreign-owner rejection,
// overlapping Copy and Present, then creates, presents and destroys a separate
// process-owned managed GPU surface through the Ring-3 ABI.
const GRAPHICS_TEST_CODE: &[u8] = &[
    0xB8, 0x09, 0x00, 0x00, 0x00, 0xBF, 0x00, 0xA0, 0x0F, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x0F,
    0x8E, 0xDA, 0x01, 0x00, 0x00, 0x48, 0x89, 0x84, 0x24, 0x60, 0xFF, 0xFF, 0xFF, 0x48, 0xC7, 0x44,
    0x24, 0x80, 0x01, 0x00, 0x00, 0x00, 0x48, 0xC7, 0x44, 0x24, 0x88, 0x00, 0x00, 0x00, 0x00, 0x48,
    0x8B, 0x84, 0x24, 0x60, 0xFF, 0xFF, 0xFF, 0x48, 0x89, 0x44, 0x24, 0x90, 0x48, 0xC7, 0x44, 0x24,
    0x98, 0x00, 0x00, 0x00, 0x00, 0x48, 0xC7, 0x44, 0x24, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x48, 0xC7,
    0x44, 0x24, 0xA8, 0x00, 0xA0, 0x0F, 0x00, 0xC7, 0x44, 0x24, 0xB0, 0xE0, 0x80, 0x20, 0xFF, 0xC7,
    0x44, 0x24, 0xB4, 0x00, 0x00, 0x00, 0x00, 0x48, 0xC7, 0x44, 0x24, 0xB8, 0x00, 0x00, 0x00, 0x00,
    0x48, 0xC7, 0x44, 0x24, 0xC0, 0x03, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x84, 0x24, 0x60, 0xFF, 0xFF,
    0xFF, 0x48, 0x89, 0x44, 0x24, 0xC8, 0x48, 0xC7, 0x44, 0x24, 0xD0, 0x00, 0x00, 0x00, 0x00, 0x48,
    0xC7, 0x44, 0x24, 0xD8, 0x00, 0x00, 0x00, 0x00, 0x48, 0xC7, 0x44, 0x24, 0xE0, 0x00, 0x00, 0x00,
    0x00, 0x48, 0xC7, 0x44, 0x24, 0xE8, 0x00, 0x00, 0x00, 0x00, 0xC7, 0x44, 0x24, 0xF0, 0x00, 0x00,
    0x00, 0x00, 0xC7, 0x44, 0x24, 0xF4, 0x80, 0x02, 0x00, 0x00, 0xC7, 0x44, 0x24, 0xF8, 0x90, 0x01,
    0x00, 0x00, 0xC7, 0x44, 0x24, 0xFC, 0x00, 0x0A, 0x00, 0x00, 0xB8, 0x03, 0x00, 0x00, 0x00, 0x48,
    0x8B, 0xBC, 0x24, 0x60, 0xFF, 0xFF, 0xFF, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x0F, 0x88, 0x0D, 0x01,
    0x00, 0x00, 0xC7, 0x44, 0x24, 0x80, 0x63, 0x00, 0x00, 0x00, 0xB8, 0x04, 0x00, 0x00, 0x00, 0x48,
    0x8D, 0x7C, 0x24, 0x80, 0xBE, 0x01, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x83, 0xF8, 0xFD, 0x0F,
    0x85, 0xEA, 0x00, 0x00, 0x00, 0xC7, 0x44, 0x24, 0x80, 0x01, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x04,
    0x25, 0x00, 0x02, 0x40, 0x00, 0x48, 0x89, 0x44, 0x24, 0x90, 0xB8, 0x04, 0x00, 0x00, 0x00, 0x48,
    0x8D, 0x7C, 0x24, 0x80, 0xBE, 0x01, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x83, 0xF8, 0xFF, 0x0F,
    0x85, 0xBA, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x84, 0x24, 0x60, 0xFF, 0xFF, 0xFF, 0x48, 0x89, 0x44,
    0x24, 0x90, 0xB8, 0x04, 0x00, 0x00, 0x00, 0x48, 0x8D, 0x7C, 0x24, 0x80, 0xBE, 0x02, 0x00, 0x00,
    0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x0F, 0x8E, 0x93, 0x00, 0x00, 0x00, 0x48, 0xC7, 0x44, 0x24,
    0x80, 0x02, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x84, 0x24, 0x60, 0xFF, 0xFF, 0xFF, 0x48, 0x89, 0x44,
    0x24, 0x88, 0x48, 0x89, 0x44, 0x24, 0x90, 0x48, 0xC7, 0x44, 0x24, 0x98, 0x00, 0x00, 0x00, 0x00,
    0x48, 0xC7, 0x44, 0x24, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x48, 0xC7, 0x44, 0x24, 0xA8, 0xFC, 0x9F,
    0x0F, 0x00, 0x48, 0xC7, 0x44, 0x24, 0xB0, 0x00, 0x00, 0x00, 0x00, 0x48, 0xC7, 0x44, 0x24, 0xB8,
    0x00, 0x00, 0x00, 0x00, 0xB8, 0x04, 0x00, 0x00, 0x00, 0x48, 0x8D, 0x7C, 0x24, 0x80, 0xBE, 0x01,
    0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x7E, 0x35, 0xB8, 0x04, 0x00, 0x00, 0x00, 0x48,
    0x8D, 0x7C, 0x24, 0xC0, 0xBE, 0x01, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x7E, 0x1F,
    0xE9, 0x2B, 0x00, 0x00, 0x00, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90,
    0x90, 0x90, 0x90, 0x90, 0xE9, 0x17, 0x00, 0x00, 0x00, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0xB8,
    0x08, 0x00, 0x00, 0x00, 0xBF, 0x01, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x0F, 0x0B, 0x90, 0x90, 0x90,
    0xB8, 0x0B, 0x00, 0x00, 0x00, 0xBF, 0x40, 0x00, 0x00, 0x00, 0xBE, 0x40, 0x00, 0x00, 0x00, 0xCD,
    0x80, 0x48, 0x85, 0xC0, 0x0F, 0x8E, 0x94, 0x00, 0x00, 0x00, 0x48, 0x89, 0x84, 0x24, 0x58, 0xFF,
    0xFF, 0xFF, 0xFC, 0x31, 0xC0, 0x48, 0x8D, 0x7C, 0x24, 0x80, 0xB9, 0x08, 0x00, 0x00, 0x00, 0xF3,
    0x48, 0xAB, 0xC7, 0x44, 0x24, 0x80, 0x04, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x84, 0x24, 0x58, 0xFF,
    0xFF, 0xFF, 0x48, 0x89, 0x44, 0x24, 0x88, 0xB8, 0x04, 0x00, 0x00, 0x00, 0x48, 0x8D, 0x7C, 0x24,
    0x80, 0xBE, 0x01, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x7E, 0x33, 0xB8, 0x0C, 0x00,
    0x00, 0x00, 0x48, 0x8B, 0xBC, 0x24, 0x58, 0xFF, 0xFF, 0xFF, 0xCD, 0x80, 0x48, 0x85, 0xC0, 0x75,
    0x3D, 0xB8, 0x0A, 0x00, 0x00, 0x00, 0x48, 0x8B, 0xBC, 0x24, 0x60, 0xFF, 0xFF, 0xFF, 0xCD, 0x80,
    0x48, 0x85, 0xC0, 0x75, 0x29, 0xB8, 0x08, 0x00, 0x00, 0x00, 0x31, 0xFF, 0xCD, 0x80, 0x0F, 0x0B,
    0xB8, 0x0C, 0x00, 0x00, 0x00, 0x48, 0x8B, 0xBC, 0x24, 0x58, 0xFF, 0xFF, 0xFF, 0xCD, 0x80, 0xB8,
    0x0A, 0x00, 0x00, 0x00, 0x48, 0x8B, 0xBC, 0x24, 0x60, 0xFF, 0xFF, 0xFF, 0xCD, 0x80, 0xB8, 0x08,
    0x00, 0x00, 0x00, 0xBF, 0x01, 0x00, 0x00, 0x00, 0xCD, 0x80, 0x0F, 0x0B,
];

fn halt() -> ! {
    loop {
        unsafe {
            asm!("cli; hlt", options(nomem, nostack));
        }
    }
}

fn destroy_failed_space(mut space: AddressSpace, original_error: &'static str) -> ! {
    match space.destroy() {
        Ok(()) => kprintln!("[PROCESS] Address space cleaned up."),
        Err(error) => {
            kprintln!("[PROCESS] Address-space cleanup failed: {}", error);
        }
    }

    kprintln!("[PROCESS] FAIL: {}", original_error);
    halt();
}

fn create_managed_test_process(extra_yield: bool) -> u64 {
    let mut space = match AddressSpace::create_kernel() {
        Ok(space) => space,
        Err(error) => {
            kprintln!("[PROCESS] FAIL: Address-space creation: {}", error);
            halt();
        }
    };

    let code_frame = match space.map_zeroed_user_page(
        USER_CODE_ADDRESS,
        UserPageFlags {
            writable: false,
            executable: true,
        },
    ) {
        Ok(frame) => frame,
        Err(error) => destroy_failed_space(space, error),
    };

    if let Err(error) = space.map_zeroed_user_page(
        USER_STACK_PAGE,
        UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        destroy_failed_space(space, error);
    }

    let code_alias = match hhdm::phys_to_virt(code_frame) {
        Some(pointer) => pointer,
        None => destroy_failed_space(space, "User code HHDM translation failed"),
    };

    if USER_CODE.len() >= 0x100
        || IPC_TEST_CODE.len() > 0x100
        || GRAPHICS_TEST_CODE.len() > 4096 - 0x400
        || BLOCKING_IPC_TEST_CODE.len() > 4096 - 0x800
    {
        destroy_failed_space(space, "Ring-3 test program does not fit its user code page");
    }
    let kernel_scanout_handle = match crate::virtio_gpu::transport_state() {
        Some(transport) if transport.gpu_resource_active && transport.gpu_resource_handle != 0 => {
            transport.gpu_resource_handle
        }
        _ => destroy_failed_space(
            space,
            "Ring-3 graphics test requires an active kernel scanout",
        ),
    };

    unsafe {
        core::ptr::copy_nonoverlapping(USER_CODE.as_ptr(), code_alias, USER_CODE.len());
        core::ptr::copy_nonoverlapping(
            USER_MESSAGE.as_ptr(),
            code_alias.add(0x100),
            USER_MESSAGE.len(),
        );
        core::ptr::copy_nonoverlapping(
            FPU_TEST_ROUTINES.as_ptr(),
            code_alias.add(0x240),
            FPU_TEST_ROUTINES.len(),
        );
        if let Err(error) = crate::fpu::install_user_test_code(code_alias, 0x240) {
            destroy_failed_space(space, error);
        }
        core::ptr::write_unaligned(code_alias.add(0x200).cast::<u64>(), kernel_scanout_handle);
        core::ptr::copy_nonoverlapping(
            IPC_TEST_CODE.as_ptr(),
            code_alias.add(0x300),
            IPC_TEST_CODE.len(),
        );
        core::ptr::copy_nonoverlapping(
            GRAPHICS_TEST_CODE.as_ptr(),
            code_alias.add(0x400),
            GRAPHICS_TEST_CODE.len(),
        );
        core::ptr::copy_nonoverlapping(
            BLOCKING_IPC_TEST_CODE.as_ptr(),
            code_alias.add(0x800),
            BLOCKING_IPC_TEST_CODE.len(),
        );
    }

    // Give the second process an additional no-peer yield and timed sleep
    // after the first process has exited. This forces the D21-G idle path.
    if extra_yield {
        // After the ELF peer exits, yield once with no peer, then sleep.
        // The scheduler must enter its kernel idle context and wake this PCB
        // from IRQ0 rather than returning EWOULDBLOCK.
        let yield_pattern = [0xB8, SYS_YIELD_NUMBER as u8, 0x00, 0x00, 0x00, 0xCD, 0x80];
        let idle_sequence = [
            0xB8,
            SYS_YIELD_NUMBER as u8,
            0x00,
            0x00,
            0x00,
            0xCD,
            0x80,
            0xB8,
            SYS_SLEEP_TICKS_NUMBER as u8,
            0x00,
            0x00,
            0x00,
            0xBF,
            0x0A,
            0x00,
            0x00,
            0x00,
            0xCD,
            0x80,
            0x48,
            0x85,
            0xC0,
            0x74,
            0x02,
            0x0F,
            0x0B,
        ];
        if USER_CODE.len() + idle_sequence.len() - yield_pattern.len() >= 0x100 {
            destroy_failed_space(space, "Idle scheduler probe exceeds the Ring-3 code region");
        }

        let yield_offset = USER_CODE
            .windows(yield_pattern.len())
            .position(|window| window == &yield_pattern[..])
            .expect("Initial yield instruction sequence not found");

        let suffix_start = yield_offset + yield_pattern.len();

        unsafe {
            core::ptr::copy(
                code_alias.add(suffix_start),
                code_alias.add(suffix_start + idle_sequence.len() - yield_pattern.len()),
                USER_CODE.len() - suffix_start,
            );

            core::ptr::copy_nonoverlapping(
                idle_sequence.as_ptr(),
                code_alias.add(yield_offset),
                idle_sequence.len(),
            );
        }

        kprintln!("[SCHED] Added no-peer yield and idle-sleep test to second process.");
    }

    // Transfer address-space ownership to the permanent process manager.
    let mut space_slot = Some(space);

    let creation = crate::process::with_process_manager(|manager| {
        let address_space = space_slot
            .take()
            .expect("Address space ownership invariant violated");

        manager.create(address_space, USER_CODE_ADDRESS, USER_STACK_TOP)
    });

    let pid = match creation {
        Ok(Ok(pid)) => pid,

        Ok(Err((returned_space, error))) => {
            destroy_failed_space(returned_space, error);
        }

        Err(error) => {
            if let Some(returned_space) = space_slot.take() {
                destroy_failed_space(returned_space, error);
            }

            kprintln!("[PROCESS] FAIL: Manager access: {}", error);
            halt();
        }
    };

    // D31/D34 give the Ring-3 IPC probe a kernel-created endpoint. The user
    // process receives only its opaque capability; sender identity is never
    // supplied by user mode. D34 arms a timer-driven test sender that waits
    // until the blocking receiver is genuinely parked.
    let endpoint = match crate::ipc::create(pid) {
        Ok(handle) => handle,
        Err(error) => {
            kprintln!(
                "[IPC-SYSCALL] FATAL: Could not create test endpoint: {:?}",
                error
            );
            halt();
        }
    };
    unsafe {
        core::ptr::write_unaligned(code_alias.add(0x220).cast::<u64>(), endpoint);
        core::ptr::write_unaligned(code_alias.add(0x228).cast::<u64>(), pid);
    }
    if let Err(error) = crate::ipc::arm_test_wakeup(pid, endpoint) {
        kprintln!(
            "[IPC-WAIT] FATAL: could not arm blocking receive regression: {:?}",
            error
        );
        halt();
    }
    pid
}

/// Create a dedicated Ring-3 input broker with only a holder-bound READ
/// capability for the aggregate keyboard/mouse event stream. Its event buffer
/// is a separate writable user page; executable code remains read-only.
fn create_input_broker(replacement: bool) -> (u64, usize) {
    let mut space = match AddressSpace::create_kernel() {
        Ok(space) => space,
        Err(error) => {
            kprintln!("[INPUT-BROKER] FAIL: address-space creation: {}", error);
            halt();
        }
    };
    let code_frame = match space.map_zeroed_user_page(
        USER_CODE_ADDRESS,
        UserPageFlags {
            writable: false,
            executable: true,
        },
    ) {
        Ok(frame) => frame,
        Err(error) => destroy_failed_space(space, error),
    };
    if let Err(error) = space.map_zeroed_user_page(
        INPUT_BROKER_DATA_PAGE,
        UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        destroy_failed_space(space, error);
    }
    if let Err(error) = space.map_zeroed_user_page(
        USER_STACK_PAGE,
        UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        destroy_failed_space(space, error);
    }
    let code_alias = match hhdm::phys_to_virt(code_frame) {
        Some(pointer) => pointer,
        None => destroy_failed_space(space, "Input broker code HHDM translation failed"),
    };
    unsafe {
        let broker_code = if replacement {
            INPUT_BROKER_REPLACEMENT_CODE
        } else {
            INPUT_BROKER_ONCE_CODE
        };
        core::ptr::copy_nonoverlapping(
            broker_code.as_ptr(),
            code_alias.add(0x900),
            broker_code.len(),
        );
        core::ptr::copy_nonoverlapping(
            INPUT_BROKER_READY.as_ptr(),
            code_alias.add(0xA00),
            INPUT_BROKER_READY.len(),
        );
        core::ptr::copy_nonoverlapping(
            INPUT_BROKER_EVENT.as_ptr(),
            code_alias.add(0xA20),
            INPUT_BROKER_EVENT.len(),
        );
    }
    let mut space_slot = Some(space);
    let creation = crate::process::with_process_manager(|manager| {
        let address_space = space_slot
            .take()
            .expect("Input broker address-space ownership invariant violated");
        manager.create(address_space, INPUT_BROKER_ENTRY, USER_STACK_TOP)
    });
    let pid = match creation {
        Ok(Ok(pid)) => pid,
        Ok(Err((returned_space, error))) => destroy_failed_space(returned_space, error),
        Err(error) => {
            if let Some(returned_space) = space_slot.take() {
                destroy_failed_space(returned_space, error);
            }
            kprintln!("[INPUT-BROKER] FAIL: process manager: {}", error);
            halt();
        }
    };
    if let Err(error) = crate::process::exempt_scheduler_service(pid) {
        kprintln!(
            "[INPUT-BROKER] FATAL: could not set service-process scheduler role: {}",
            error
        );
        halt();
    }
    let capability = match crate::capability::grant_input_reader(pid) {
        Ok(handle) => handle,
        Err(error) => {
            kprintln!("[INPUT-BROKER] FATAL: capability grant: {}", error);
            halt();
        }
    };
    unsafe {
        core::ptr::write_unaligned(code_alias.add(0x220).cast::<u64>(), capability);
    }
    kprintln!(
        "[INPUT-BROKER] Created Ring-3 broker PID {} with READ-only input capability.",
        pid
    );
    (pid, code_alias as usize)
}

/// Create a Ring-3 input client with no device capability and no writable
/// access to kernel input queues. It receives only through delegated IPC READ.
fn create_input_client(client_b: bool) -> (u64, usize, usize) {
    let mut space = match AddressSpace::create_kernel() {
        Ok(space) => space,
        Err(error) => {
            kprintln!("[INPUT-CLIENT] FAIL: address-space creation: {}", error);
            halt();
        }
    };
    let code_frame = match space.map_zeroed_user_page(
        USER_CODE_ADDRESS,
        UserPageFlags {
            writable: false,
            executable: true,
        },
    ) {
        Ok(frame) => frame,
        Err(error) => destroy_failed_space(space, error),
    };
    let data_frame = match space.map_zeroed_user_page(
        INPUT_CLIENT_DATA_PAGE,
        UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        Ok(frame) => frame,
        Err(error) => destroy_failed_space(space, error),
    };
    if let Err(error) = space.map_zeroed_user_page(
        USER_STACK_PAGE,
        UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        destroy_failed_space(space, error);
    }
    let data_alias = match hhdm::phys_to_virt(data_frame) {
        Some(pointer) => pointer,
        None => destroy_failed_space(space, "Input client data HHDM translation failed"),
    };
    let code_alias = match hhdm::phys_to_virt(code_frame) {
        Some(pointer) => pointer,
        None => destroy_failed_space(space, "Input client code HHDM translation failed"),
    };
    unsafe {
        let client_code = if client_b {
            INPUT_CLIENT_CODE_B
        } else {
            INPUT_CLIENT_CODE_A
        };
        core::ptr::copy_nonoverlapping(
            client_code.as_ptr(),
            code_alias.add(0x900),
            client_code.len(),
        );
        let marker = if client_b {
            INPUT_CLIENT2_EVENT
        } else {
            INPUT_CLIENT_EVENT
        };
        core::ptr::copy_nonoverlapping(marker.as_ptr(), code_alias.add(0xA20), marker.len());
    }
    let mut space_slot = Some(space);
    let creation = crate::process::with_process_manager(|manager| {
        let address_space = space_slot
            .take()
            .expect("Input client address-space ownership invariant violated");
        manager.create(address_space, INPUT_BROKER_ENTRY, USER_STACK_TOP)
    });
    let pid = match creation {
        Ok(Ok(pid)) => pid,
        Ok(Err((returned_space, error))) => destroy_failed_space(returned_space, error),
        Err(error) => {
            if let Some(returned_space) = space_slot.take() {
                destroy_failed_space(returned_space, error);
            }
            kprintln!("[INPUT-CLIENT] FAIL: process manager: {}", error);
            halt();
        }
    };
    if let Err(error) = crate::process::exempt_scheduler_service(pid) {
        kprintln!(
            "[INPUT-CLIENT] FATAL: could not set service-process scheduler role: {}",
            error
        );
        halt();
    }
    kprintln!(
        "[INPUT-CLIENT] Created Ring-3 input client PID {} with no device capability.",
        pid
    );
    (pid, code_alias as usize, data_alias as usize)
}

/// Called only after a process has been detached, terminated and reaped.
/// Client records are retired first. If the active broker exits during the
/// one-shot lifecycle probe, a fresh Ring-3 broker is created and every
/// remaining client receives a newly delegated READ-only endpoint handle.
pub(crate) fn on_process_reaped(pid: u64) {
    for index in 0..INPUT_CLIENT_PIDS.len() {
        if INPUT_CLIENT_PIDS[index]
            .compare_exchange(pid, 0, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            INPUT_CLIENT_DATA[index].store(0, Ordering::Release);
            kprintln!(
                "[INPUT-LIFECYCLE] Client PID {} retired from broker supervisor slot {}.",
                pid,
                index
            );
        }
    }

    if INPUT_BROKER_PID
        .compare_exchange(pid, 0, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return;
    }
    if INPUT_BROKER_RESTARTS
        .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        kprintln!("[INPUT-LIFECYCLE] Broker PID {} exited after the replacement generation; no further restart is armed.", pid);
        return;
    }

    kprintln!(
        "[INPUT-LIFECYCLE] Ring-3 broker PID {} exited; creating replacement generation.",
        pid
    );
    let (replacement_pid, replacement_code_alias) = create_input_broker(true);
    let master = match crate::ipc::create(replacement_pid) {
        Ok(handle) => handle,
        Err(error) => {
            kprintln!(
                "[INPUT-LIFECYCLE] FATAL: replacement endpoint creation: {:?}",
                error
            );
            halt();
        }
    };
    unsafe {
        core::ptr::write_unaligned(
            (replacement_code_alias as *mut u8).add(0x228).cast::<u64>(),
            master,
        );
    }

    let mut rebound = 0usize;
    for index in 0..INPUT_CLIENT_PIDS.len() {
        let client_pid = INPUT_CLIENT_PIDS[index].load(Ordering::Acquire);
        let data_alias = INPUT_CLIENT_DATA[index].load(Ordering::Acquire);
        if client_pid == 0 || data_alias == 0 {
            continue;
        }
        let read_handle =
            match crate::ipc::register_input_subscriber(replacement_pid, master, client_pid) {
                Ok(handle) => handle,
                Err(error) => {
                    kprintln!(
                        "[INPUT-LIFECYCLE] FATAL: rebind client PID {}: {:?}",
                        client_pid,
                        error
                    );
                    halt();
                }
            };
        unsafe {
            core::ptr::write_unaligned((data_alias as *mut u64), read_handle);
        }
        rebound += 1;
        kprintln!("[INPUT-LIFECYCLE] Rebound client PID {} to replacement broker {} with READ-only authority.", client_pid, replacement_pid);
    }
    INPUT_BROKER_PID.store(replacement_pid, Ordering::Release);
    kprintln!(
        "[INPUT-LIFECYCLE] PASS: Ring-3 broker replaced {} -> {}; live clients rebound={}.",
        pid,
        replacement_pid,
        rebound
    );
}

pub fn test() -> ! {
    unsafe {
        asm!("cli", options(nomem, nostack));
    }

    match graphics_test_code_self_test() {
        Ok(()) => kprintln!("[COPPERLIST] PASS: Ring-3 graphics bytecode geometry and managed-surface ABI contract verified."),
        Err(error) => {
            kprintln!("[COPPERLIST] FATAL: {}", error);
            halt();
        }
    }

    match crate::syscall::user_range_self_test() {
        Ok(()) => kprintln!("[SYSCALL] PASS: User pointer range overflow, page-boundary and zero-length checks verified."),
        Err(error) => {
            kprintln!("[SYSCALL] FATAL: User pointer range validation: {}", error);
            halt();
        }
    }

    let ring0_top = crate::gdt::ring0_stack_top();

    if ring0_top == 0 || ring0_top & 0xF != 0 {
        kprintln!("[RING3] FAIL: TSS.RSP0 is invalid or unaligned.");
        halt();
    }

    kprintln!("");
    kprintln!("========== AERA PREEMPTIVE SCHEDULER TEST ==========");
    kprintln!("[RING3] Initial kernel stack: {:#018x}", ring0_top);
    kprintln!("[SCHED] Kernel IF is clear during setup; Ring-3 IRET enables IRQ preemption.");
    kprintln!("[SCHED] Cooperative Yield, timer preemption, and dedicated idle dispatch enabled.");
    kprintln!("[SCHED] Creating two independent Ring-3 processes.");

    let first_pid = match crate::elf::create_test_process() {
        Ok(pid) => pid,
        Err(error) => {
            kprintln!("[ELF] FAIL: Process creation: {}", error);
            halt();
        }
    };
    let linux_abi_pid = match crate::elf::create_linux_test_process() {
        Ok(pid) => pid,
        Err(error) => {
            kprintln!(
                "[LINUX-ABI] FATAL: static smoke process creation failed: {}",
                error
            );
            halt();
        }
    };
    let linux_l2b_pid = match crate::elf::create_linux_l2b_test_process() {
        Ok(pid) => pid,
        Err(error) => {
            kprintln!(
                "[LINUX-ABI] FATAL: L2-B execve process creation failed: {}",
                error
            );
            halt();
        }
    };
    let second_pid = create_managed_test_process(true);
    let (input_broker_pid, broker_code_alias) = create_input_broker(false);
    let (input_client_pid, _client_code_alias, client_data_alias) = create_input_client(false);
    let (input_client2_pid, _client2_code_alias, client2_data_alias) = create_input_client(true);
    let broker_endpoint = match crate::ipc::create(input_broker_pid) {
        Ok(handle) => handle,
        Err(error) => {
            kprintln!("[INPUT-BROKER] FATAL: endpoint creation: {:?}", error);
            halt();
        }
    };
    let client_read_cap = match crate::ipc::register_input_subscriber(
        input_broker_pid,
        broker_endpoint,
        input_client_pid,
    ) {
        Ok(handle) => handle,
        Err(error) => {
            kprintln!("[INPUT-BROKER] FATAL: client 1 subscription: {:?}", error);
            halt();
        }
    };
    let client2_read_cap = match crate::ipc::register_input_subscriber(
        input_broker_pid,
        broker_endpoint,
        input_client2_pid,
    ) {
        Ok(handle) => handle,
        Err(error) => {
            kprintln!("[INPUT-BROKER] FATAL: client 2 subscription: {:?}", error);
            halt();
        }
    };
    unsafe {
        core::ptr::write_unaligned(
            (broker_code_alias as *mut u8).add(0x228).cast::<u64>(),
            broker_endpoint,
        );
        core::ptr::write_unaligned((client_data_alias as *mut u64), client_read_cap);
        core::ptr::write_unaligned((client2_data_alias as *mut u64), client2_read_cap);
    }
    INPUT_BROKER_PID.store(input_broker_pid, Ordering::Release);
    INPUT_CLIENT_PIDS[0].store(input_client_pid, Ordering::Release);
    INPUT_CLIENT_PIDS[1].store(input_client2_pid, Ordering::Release);
    INPUT_CLIENT_DATA[0].store(client_data_alias, Ordering::Release);
    INPUT_CLIENT_DATA[1].store(client2_data_alias, Ordering::Release);
    kprintln!("[INPUT-BROKER] D37-B2 subscriptions active: client PIDs {} and {}; independent READ-only queues.", input_client_pid, input_client2_pid);

    kprintln!(
        "[LINUX-ABI] L2-B execve test process PID {} scheduled.",
        linux_l2b_pid
    );
    kprintln!(
        "[PROCESS] Created PID {}, PID {}, input broker PID {}, and input client PIDs {} and {}.",
        first_pid,
        second_pid,
        input_broker_pid,
        input_client_pid,
        input_client2_pid
    );
    kprintln!("[PROCESS] Each process has its own address space and kernel stack.");
    kprintln!("[LINUX-ABI] L1 static Linux x86-64 test process PID {} queued behind the native ABI regression process.", linux_abi_pid);
    kprintln!(
        "[SYSCALL] Ring-3 ABI, timed sleep/idle wakeup, TheLevel, and CopperList checks enabled."
    );

    crate::process::run(first_pid);
}
