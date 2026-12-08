use crate::kprintln;
use crate::sync::{IrqSpinLock, IrqSpinLockGuard};

const PAGE_SIZE: u64 = 4096;
const MIN_ALLOC_ADDRESS: u64 = 0x100000;
const MAX_USABLE_RANGES: usize = 128;
const FREE_FRAME_CAPACITY: usize = 4096;

const LIMINE_MEMMAP_REQUEST_ID: [u64; 4] = [
    0xc7b1_dd30_df4c_8b88,
    0x0a82_e883_a194_f07b,
    0x67cf_3d9d_378a_806f,
    0xe304_acdf_c50c_3c62,
];

const MEMMAP_USABLE: u64 = 0;
const MEMMAP_RESERVED: u64 = 1;
const MEMMAP_ACPI_RECLAIMABLE: u64 = 2;
const MEMMAP_ACPI_NVS: u64 = 3;
const MEMMAP_BAD_MEMORY: u64 = 4;
const MEMMAP_BOOTLOADER_RECLAIMABLE: u64 = 5;
const MEMMAP_EXECUTABLE_AND_MODULES: u64 = 6;
const MEMMAP_FRAMEBUFFER: u64 = 7;
const MEMMAP_RESERVED_MAPPED: u64 = 8;

#[repr(C)]
pub struct LimineMemmapEntry {
    base: u64,
    length: u64,
    mem_type: u64,
}

#[repr(C)]
pub struct LimineMemmapResponse {
    revision: u64,
    entry_count: u64,
    entries: *mut *mut LimineMemmapEntry,
}

#[repr(C, align(8))]
struct LimineMemmapRequest {
    id: [u64; 4],
    revision: u64,
    response: *mut LimineMemmapResponse,
}

#[used]
#[link_section = ".limine_requests"]
static mut MEMMAP_REQUEST: LimineMemmapRequest = LimineMemmapRequest {
    id: LIMINE_MEMMAP_REQUEST_ID,
    revision: 0,
    response: core::ptr::null_mut(),
};

#[derive(Clone, Copy)]
struct FrameRange {
    start: u64,
    next: u64,
    end: u64,
}

impl FrameRange {
    const EMPTY: Self = Self {
        start: 0,
        next: 0,
        end: 0,
    };
}

struct FrameAllocator {
    ranges: [FrameRange; MAX_USABLE_RANGES],
    count: usize,
    current: usize,
    free_frames: [u64; FREE_FRAME_CAPACITY],
    free_count: usize,
    total_bytes: u64,
    initialized: bool,
}

impl FrameAllocator {
    const fn new() -> Self {
        Self {
            ranges: [FrameRange::EMPTY; MAX_USABLE_RANGES],
            count: 0,
            current: 0,
            free_frames: [0; FREE_FRAME_CAPACITY],
            free_count: 0,
            total_bytes: 0,
            initialized: false,
        }
    }
}

// D24-I: the complete PMM state (range cursors and released-frame stack) is
// protected by one IRQ-save lock. Rank 10 precedes ownership metadata (rank 20).
const FRAME_ALLOCATOR_LOCK_RANK: u16 = 10;
static ALLOCATOR: IrqSpinLock<FrameAllocator> =
    IrqSpinLock::new(FrameAllocator::new(), FRAME_ALLOCATOR_LOCK_RANK);

/// Opaque guard used only by the D24-I forced-contention test.
pub(crate) struct FrameAllocatorTestGuard {
    _guard: IrqSpinLockGuard<'static, FrameAllocator>,
}

fn memory_type_name(mem_type: u64) -> &'static str {
    match mem_type {
        MEMMAP_USABLE => "Usable",
        MEMMAP_RESERVED => "Reserved",
        MEMMAP_ACPI_RECLAIMABLE => "ACPI Reclaimable",
        MEMMAP_ACPI_NVS => "ACPI NVS",
        MEMMAP_BAD_MEMORY => "Bad Memory",
        MEMMAP_BOOTLOADER_RECLAIMABLE => "Bootloader Reclaimable",
        MEMMAP_EXECUTABLE_AND_MODULES => "Kernel/Modules",
        MEMMAP_FRAMEBUFFER => "Framebuffer",
        MEMMAP_RESERVED_MAPPED => "Reserved Mapped",
        _ => "Unknown",
    }
}

fn align_up(value: u64) -> Option<u64> {
    value
        .checked_add(PAGE_SIZE - 1)
        .map(|v| v & !(PAGE_SIZE - 1))
}

/// Reads the Limine map and constructs a conservative list of allocatable
/// physical page ranges. Only complete pages in type-0 regions are included.
/// Return true if a physical range overlaps usable RAM.
///
/// Invalid or unavailable memory-map information is treated conservatively.
pub fn range_overlaps_usable_ram(base: u64, length: u64) -> bool {
    if length == 0 {
        return true;
    }

    let end = match base.checked_add(length) {
        Some(end) => end,
        None => return true,
    };

    unsafe {
        let response = core::ptr::addr_of!(MEMMAP_REQUEST.response).read();

        if response.is_null() {
            return true;
        }

        let response_ref = &*response;
        let count = response_ref.entry_count;
        let entries = response_ref.entries;

        if count == 0 || count > 4096 || entries.is_null() {
            return true;
        }

        for index in 0..count as usize {
            let entry_ptr = entries.add(index).read();

            if entry_ptr.is_null() {
                return true;
            }

            let entry = &*entry_ptr;

            if entry.mem_type != MEMMAP_USABLE {
                continue;
            }

            let entry_end = match entry.base.checked_add(entry.length) {
                Some(value) => value,
                None => return true,
            };

            if base < entry_end && entry.base < end {
                return true;
            }
        }
    }

    false
}

pub fn init() {
    kprintln!("");
    kprintln!("========== AERA PHYSICAL MEMORY MAP ==========");

    // Construct privately, then publish the complete allocator state under
    // the production lock. No CPU can observe a partially built range table.
    unsafe {
        let mut allocator = FrameAllocator::new();
        let response = core::ptr::addr_of!(MEMMAP_REQUEST.response).read();

        if response.is_null() {
            kprintln!("[MEMORY] ERROR: No Limine memory-map response.");
            return;
        }

        let response_ref = &*response;
        let count = response_ref.entry_count;
        let entries = response_ref.entries;

        if count == 0 || count > 4096 || entries.is_null() {
            kprintln!("[MEMORY] ERROR: Invalid memory-map response.");
            return;
        }

        kprintln!("[MEMORY] Response revision: {}", response_ref.revision);
        kprintln!("[MEMORY] Memory regions: {}", count);
        kprintln!("----------------------------------------------");

        let mut reported_usable = 0u64;
        let mut range_overflow = false;

        for index in 0..count as usize {
            let entry_ptr = entries.add(index).read();
            if entry_ptr.is_null() {
                kprintln!("[MEMORY] WARNING: Null entry {}", index);
                continue;
            }
            let entry = &*entry_ptr;
            kprintln!(
                "[MEMORY] {:02}: base={:#018x} length={:#018x} type={} ({})",
                index,
                entry.base,
                entry.length,
                entry.mem_type,
                memory_type_name(entry.mem_type)
            );
            if entry.mem_type != MEMMAP_USABLE {
                continue;
            }
            reported_usable = reported_usable.saturating_add(entry.length);
            let raw_end = match entry.base.checked_add(entry.length) {
                Some(end) => end,
                None => continue,
            };
            let start = match align_up(entry.base.max(MIN_ALLOC_ADDRESS)) {
                Some(start) => start,
                None => continue,
            };
            let end = raw_end & !(PAGE_SIZE - 1);
            if start >= end {
                continue;
            }
            if allocator.count == MAX_USABLE_RANGES {
                range_overflow = true;
                break;
            }
            allocator.ranges[allocator.count] = FrameRange {
                start,
                next: start,
                end,
            };
            allocator.count += 1;
            allocator.total_bytes = allocator.total_bytes.saturating_add(end - start);
        }

        kprintln!("----------------------------------------------");
        kprintln!(
            "[MEMORY] Limine usable RAM: {} MiB",
            reported_usable / (1024 * 1024)
        );
        if range_overflow {
            kprintln!("[PMM] ERROR: Too many usable memory ranges.");
            kprintln!("[PMM] Allocator disabled for safety.");
            return;
        }
        allocator.current = 0;
        allocator.initialized = allocator.count != 0;
        kprintln!("[PMM] Usable ranges: {}", allocator.count);
        kprintln!(
            "[PMM] Allocatable memory: {} MiB",
            allocator.total_bytes / (1024 * 1024)
        );
        kprintln!(
            "[PMM] Available frames: {}",
            allocator.total_bytes / PAGE_SIZE
        );

        if allocator.initialized {
            kprintln!("[PMM] Physical frame allocator initialized.");
        } else {
            kprintln!("[PMM] ERROR: No allocatable physical frames.");
        }

        let mut published = match ALLOCATOR.lock_irqsave() {
            Ok(guard) => guard,
            Err(error) => {
                kprintln!("[PMM] FATAL: Could not publish allocator state: {}", error);
                return;
            }
        };
        *published = allocator;
    }

    test_frame_reuse();
}

/// Allocate one 4 KiB physical frame under the production PMM lock.
///
/// Returns its physical address. It does not map or zero the frame. The
/// allocator metadata is serialized across online CPUs; callers remain
/// responsible for the lifetime and mapping state of frames they own.
pub fn allocate_frame() -> Option<u64> {
    let mut allocator = ALLOCATOR.lock_irqsave().ok()?;
    if !allocator.initialized {
        return None;
    }
    if allocator.free_count != 0 {
        allocator.free_count -= 1;
        return Some(allocator.free_frames[allocator.free_count]);
    }
    while allocator.current < allocator.count {
        let current = allocator.current;
        let range = &mut allocator.ranges[current];
        if range.next < range.end {
            let frame = range.next;
            range.next += PAGE_SIZE;
            return Some(frame);
        }
        allocator.current += 1;
    }
    None
}

/// Return one previously allocated frame to the PMM.
pub(crate) fn free_frame(physical: u64) -> Result<(), &'static str> {
    free_frames(core::slice::from_ref(&physical))
}

/// Atomically return multiple previously allocated frames to the PMM.
///
/// Every frame is validated before any frame is released while the PMM lock
/// is held. The caller must have exclusive ownership of every frame and ensure
/// none remain mapped or otherwise in use.
pub(crate) fn free_frames(frames: &[u64]) -> Result<(), &'static str> {
    if frames.is_empty() {
        return Ok(());
    }
    let mut allocator = ALLOCATOR.lock_irqsave()?;
    if !allocator.initialized {
        return Err("Physical allocator is not initialized");
    }
    if frames.len() > FREE_FRAME_CAPACITY - allocator.free_count {
        return Err("Physical frame free stack lacks capacity");
    }
    // Validate the entire batch while holding the same lock used by allocation.
    for (index, &physical) in frames.iter().enumerate() {
        if physical == 0 || physical & (PAGE_SIZE - 1) != 0 {
            return Err("Invalid physical frame address");
        }
        let was_allocated = allocator.ranges[..allocator.count]
            .iter()
            .any(|range| physical >= range.start && physical < range.next && physical < range.end);
        if !was_allocated {
            return Err("Frame is outside allocated usable memory");
        }
        if allocator.free_frames[..allocator.free_count].contains(&physical) {
            return Err("Physical frame was already released");
        }
        if frames[..index].contains(&physical) {
            return Err("Duplicate frame in release batch");
        }
    }
    // Commit only after every element has passed validation.
    for &physical in frames {
        // Copy the index before mutably indexing the backing array. Keeping
        // the scalar local avoids overlapping field borrows on stable Rust.
        let free_count = allocator.free_count;
        allocator.free_frames[free_count] = physical;
        allocator.free_count = free_count + 1;
    }
    Ok(())
}

/// Return the total number of frames currently available for allocation.
/// Used by D24-I to prove that cross-core allocate/release cycles restore state.
pub(crate) fn test_available_frames() -> Result<u64, &'static str> {
    let allocator = ALLOCATOR.lock_irqsave()?;
    if !allocator.initialized {
        return Err("Physical allocator is not initialized");
    }
    let range_frames = allocator.ranges[..allocator.count]
        .iter()
        .map(|range| (range.end.saturating_sub(range.next)) / PAGE_SIZE)
        .sum::<u64>();
    Ok(range_frames + allocator.free_count as u64)
}

/// Prove the AP actually encountered the BSP-held production PMM lock.
/// A successful try-lock means the BSP released too early and is not accepted.
pub(crate) fn test_observe_contention() -> Result<bool, &'static str> {
    match ALLOCATOR.try_lock_irqsave() {
        Ok(guard) => {
            drop(guard);
            Ok(false)
        }
        Err("Lock is already held") => Ok(true),
        Err(error) => Err(error),
    }
}

/// Hold the real allocator lock so the AP IPI test must block on allocate/free.
pub(crate) fn hold_for_contention_test() -> Result<FrameAllocatorTestGuard, &'static str> {
    Ok(FrameAllocatorTestGuard {
        _guard: ALLOCATOR.lock_irqsave()?,
    })
}

fn test_frame_reuse() {
    // Invalid addresses must never enter the free-frame stack.
    for invalid in [0, 1, u64::MAX & !(PAGE_SIZE - 1)] {
        if free_frame(invalid).is_ok() {
            kprintln!(
                "[PMM] FAIL: Invalid frame address accepted: {:#018x}",
                invalid
            );
            return;
        }
    }

    kprintln!("[PMM] PASS: Invalid frame releases rejected.");

    let Some(frame) = allocate_frame() else {
        kprintln!("[PMM] Reuse test skipped: no frame available.");
        return;
    };

    if free_frame(frame).is_err() {
        kprintln!("[PMM] FAIL: Could not release test frame.");
        return;
    }

    // A second release while the frame is already on the free stack
    // must be rejected.
    if free_frame(frame).is_ok() {
        kprintln!("[PMM] FAIL: Double-free was accepted.");
        return;
    }

    kprintln!("[PMM] PASS: Immediate double-free rejected.");

    match allocate_frame() {
        Some(reused) if reused == frame => {
            if free_frame(reused).is_ok() {
                kprintln!("[PMM] PASS: Released frame safely reused.");
            } else {
                kprintln!("[PMM] FAIL: Could not restore test frame.");
            }
        }
        Some(other) => {
            let _ = free_frame(other);
            kprintln!("[PMM] FAIL: Released frame was not reused.");
        }
        None => {
            kprintln!("[PMM] FAIL: Allocation failed after frame release.");
        }
    }
    test_batch_release();
}

fn test_batch_release() {
    kprintln!("[PMM] Testing atomic batch release...");

    // Test 1: an invalid frame must reject the entire batch.
    let Some(frame) = allocate_frame() else {
        kprintln!("[PMM] FAIL: Could not allocate batch test frame.");
        return;
    };

    let invalid_batch = [frame, u64::MAX & !(PAGE_SIZE - 1)];

    if free_frames(&invalid_batch).is_ok() {
        kprintln!("[PMM] FAIL: Invalid batch was accepted.");
        let _ = free_frame(frame);
        return;
    }

    // If the first frame was partially released, this must fail.
    if free_frame(frame).is_err() {
        kprintln!("[PMM] FAIL: Invalid batch partially released a frame.");
        return;
    }

    if allocate_frame() != Some(frame) {
        kprintln!("[PMM] FAIL: Invalid batch altered frame availability.");
        return;
    }

    if free_frame(frame).is_err() {
        kprintln!("[PMM] FAIL: Could not restore invalid-batch test frame.");
        return;
    }

    kprintln!("[PMM] PASS: Invalid batch released nothing.");

    // Test 2: duplicate frames must reject the entire batch.
    let Some(frame) = allocate_frame() else {
        kprintln!("[PMM] FAIL: Could not allocate duplicate test frame.");
        return;
    };

    let duplicate_batch = [frame, frame];

    if free_frames(&duplicate_batch).is_ok() {
        kprintln!("[PMM] FAIL: Duplicate batch was accepted.");
        return;
    }

    if free_frame(frame).is_err() {
        kprintln!("[PMM] FAIL: Duplicate batch partially released a frame.");
        return;
    }

    if allocate_frame() != Some(frame) {
        kprintln!("[PMM] FAIL: Duplicate batch altered frame availability.");
        return;
    }

    if free_frame(frame).is_err() {
        kprintln!("[PMM] FAIL: Could not restore duplicate test frame.");
        return;
    }

    kprintln!("[PMM] PASS: Duplicate batch released nothing.");
    kprintln!("[PMM] PASS: Atomic batch-release tests completed.");
}
