//! TheLevel page-backed shared-resource manager.
//!
//! Fixed-capacity, no_std, no heap. Resource pages are independently owned
//! from process address spaces and can be non-contiguous in physical memory.
//! All manager operations require interrupts disabled (single-core model).

use crate::{hhdm, memory, ownership};

const PAGE_SIZE: u64 = 4096;
const MAX_RESOURCES: usize = 128;
const MAX_RESOURCE_PAGES: usize = 256;
pub const MAX_BUFFER_BYTES: u64 = MAX_RESOURCE_PAGES as u64 * PAGE_SIZE;
const NONE: u32 = u32::MAX;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
#[allow(dead_code)] // Generic state machine retained for non-VirtIO backends; current VirtIO path uses pin_for_device.
pub enum ResourceState {
    CpuOwned,
    PreparingDevice,
    DeviceOwned,
    ReturningCpu,
}

#[derive(Clone, Copy)]
struct Resource {
    generation: u32,
    owner_pid: u64,
    byte_len: u64,
    first_record: u32,
    page_count: u16,
    device_pins: u16,
    state: ResourceState,
    active: bool,
}

impl Resource {
    const EMPTY: Self = Self {
        generation: 0,
        owner_pid: 0,
        byte_len: 0,
        first_record: NONE,
        page_count: 0,
        device_pins: 0,
        state: ResourceState::CpuOwned,
        active: false,
    };
}

static mut RESOURCES: [Resource; MAX_RESOURCES] = [Resource::EMPTY; MAX_RESOURCES];

/// Kernel-only device synchronization contract.
///
/// The page list contains physical page bases, not DMA addresses. A hardware
/// backend must establish DMA reachability/mappings before using the pages.
#[allow(dead_code)] // Reserved backend contract; no asynchronous device transition is enabled yet.
pub trait DeviceBackend {
    type Error;

    fn sync_for_device(&mut self, physical_pages: &[u64], byte_len: u64)
        -> Result<(), Self::Error>;

    fn wait_for_device(&mut self, physical_pages: &[u64], byte_len: u64)
        -> Result<(), Self::Error>;

    fn sync_for_cpu(&mut self, physical_pages: &[u64], byte_len: u64) -> Result<(), Self::Error>;
}

fn interrupts_disabled() -> bool {
    let flags: u64;
    unsafe {
        core::arch::asm!(
            "pushfq",
            "pop {}",
            out(reg) flags,
            options(nomem, preserves_flags)
        );
    }
    flags & (1 << 9) == 0
}

fn require_context() -> Result<(), &'static str> {
    if !interrupts_disabled() {
        return Err("TheLevel resource operations require interrupts disabled");
    }
    Ok(())
}

fn read_slot(slot: usize) -> Resource {
    unsafe { core::ptr::read_volatile(core::ptr::addr_of!(RESOURCES).cast::<Resource>().add(slot)) }
}

fn write_slot(slot: usize, resource: Resource) {
    unsafe {
        core::ptr::write_volatile(
            core::ptr::addr_of_mut!(RESOURCES)
                .cast::<Resource>()
                .add(slot),
            resource,
        );
    }
}

fn encode_handle(slot: usize, generation: u32) -> u64 {
    ((generation as u64) << 32) | ((slot as u64) + 1)
}

fn decode_handle(handle: u64) -> Result<(usize, u32), &'static str> {
    let slot_field = handle as u32;
    let generation = (handle >> 32) as u32;

    if slot_field == 0 || generation == 0 {
        return Err("Invalid TheLevel handle");
    }

    let slot = (slot_field - 1) as usize;
    if slot >= MAX_RESOURCES {
        return Err("TheLevel handle slot is out of range");
    }

    Ok((slot, generation))
}

fn owned_resource(handle: u64, owner_pid: u64) -> Result<(usize, Resource), &'static str> {
    require_context()?;

    let (slot, generation) = decode_handle(handle)?;
    let resource = read_slot(slot);

    if !resource.active || resource.generation != generation {
        return Err("Stale or inactive TheLevel handle");
    }

    if resource.owner_pid != owner_pid {
        return Err("TheLevel resource belongs to another process");
    }

    Ok((slot, resource))
}

fn rollback_pages(frames: &[u64], records: &[u32]) -> Result<(), &'static str> {
    memory::free_frames(frames)?;

    for &record in records {
        ownership::release(record)?;
    }

    Ok(())
}

fn collect_pages(
    resource: &Resource,
    frames: &mut [u64; MAX_RESOURCE_PAGES],
    records: &mut [u32; MAX_RESOURCE_PAGES],
) -> Result<(), &'static str> {
    let count = resource.page_count as usize;

    if count == 0 || count > MAX_RESOURCE_PAGES {
        return Err("Invalid TheLevel page count");
    }

    let mut current = resource.first_record;

    for index in 0..count {
        if current == NONE {
            return Err("TheLevel page chain ended early");
        }

        frames[index] = ownership::frame(current)?;
        records[index] = current;

        let next = ownership::next(current)?;

        if index + 1 == count {
            if next != NONE {
                return Err("TheLevel page chain exceeds its recorded length");
            }
        } else if next == NONE {
            return Err("TheLevel page chain is incomplete");
        }

        current = next;
    }

    Ok(())
}

/// Allocate a zeroed, page-backed resource for one process.
///
/// Returns a 64-bit opaque handle. It is not a physical or virtual address.
pub fn allocate(owner_pid: u64, byte_len: u64) -> Result<u64, &'static str> {
    require_context()?;

    if owner_pid == 0 || byte_len == 0 {
        return Err("Invalid TheLevel owner or buffer size");
    }

    let rounded = byte_len
        .checked_add(PAGE_SIZE - 1)
        .ok_or("TheLevel buffer size overflow")?;
    let page_count = rounded / PAGE_SIZE;

    if page_count == 0 || page_count as usize > MAX_RESOURCE_PAGES {
        return Err("TheLevel buffer exceeds the per-resource page limit");
    }

    let mut selected = None;
    for slot in 0..MAX_RESOURCES {
        if !read_slot(slot).active {
            selected = Some(slot);
            break;
        }
    }

    let slot = selected.ok_or("TheLevel resource table is full")?;
    let old = read_slot(slot);
    // Keep bit 63 clear so a handle can be returned as a positive i64.
    let mut generation = old.generation.wrapping_add(1) & 0x7fff_ffff;
    if generation == 0 {
        generation = 1;
    }

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];
    let mut allocated = 0usize;
    let mut previous = NONE;

    for index in 0..page_count as usize {
        let frame = match memory::allocate_frame() {
            Some(frame) => frame,
            None => {
                let _ = rollback_pages(&frames[..allocated], &records[..allocated]);
                return Err("Physical memory exhausted allocating TheLevel buffer");
            }
        };

        let Some(virtual_address) = hhdm::phys_to_virt(frame) else {
            let _ = memory::free_frame(frame);
            let _ = rollback_pages(&frames[..allocated], &records[..allocated]);
            return Err("HHDM unavailable for TheLevel buffer");
        };

        unsafe {
            core::ptr::write_bytes(virtual_address, 0, PAGE_SIZE as usize);
        }

        let record = match ownership::allocate(frame) {
            Ok(record) => record,
            Err(error) => {
                let _ = memory::free_frame(frame);
                let _ = rollback_pages(&frames[..allocated], &records[..allocated]);
                return Err(error);
            }
        };

        frames[allocated] = frame;
        records[allocated] = record;
        allocated += 1;

        if previous != NONE {
            if let Err(error) = ownership::set_next(previous, record) {
                let _ = rollback_pages(&frames[..allocated], &records[..allocated]);
                return Err(error);
            }
        }

        previous = record;

        // Keep the loop index explicit: page allocation is deliberately
        // independent of physical contiguity.
        let _ = index;
    }

    write_slot(
        slot,
        Resource {
            generation,
            owner_pid,
            byte_len,
            first_record: records[0],
            page_count: page_count as u16,
            device_pins: 0,
            state: ResourceState::CpuOwned,
            active: true,
        },
    );

    Ok(encode_handle(slot, generation))
}

/// Return the logical size of a process-owned buffer.
pub fn buffer_len(handle: u64, owner_pid: u64) -> Result<u64, &'static str> {
    let (_, resource) = owned_resource(handle, owner_pid)?;
    Ok(resource.byte_len)
}

/// Validate a byte range while the CPU owns the resource.
///
/// `write` is retained in the interface for future capability-right checks.
pub fn validate_range(
    handle: u64,
    owner_pid: u64,
    offset: u64,
    length: u64,
    _write: bool,
) -> Result<(), &'static str> {
    let (_, resource) = owned_resource(handle, owner_pid)?;

    if resource.state != ResourceState::CpuOwned {
        return Err("TheLevel buffer is not CPU-owned");
    }

    if length == 0 {
        return Err("TheLevel range is empty");
    }

    let end = offset
        .checked_add(length)
        .ok_or("TheLevel range overflow")?;

    if end > resource.byte_len {
        return Err("TheLevel range exceeds the buffer");
    }

    Ok(())
}

/// Fill a CPU-owned resource range with repeated little-endian u32 values.
/// Device pins do not prevent CPU writes while the resource remains CPU-owned;
/// the backend serializes these writes before issuing any GPU transfer.
pub fn fill_range(
    handle: u64,
    owner_pid: u64,
    offset: u64,
    length: u64,
    value: u32,
) -> Result<(), &'static str> {
    let (_, resource) = owned_resource(handle, owner_pid)?;
    if resource.state != ResourceState::CpuOwned {
        return Err("TheLevel fill requires CPU ownership");
    }
    if offset & 3 != 0 || length == 0 || length & 3 != 0 {
        return Err("TheLevel fill range must be non-empty and u32-aligned");
    }
    let end = offset
        .checked_add(length)
        .ok_or("TheLevel fill range overflow")?;
    if end > resource.byte_len {
        return Err("TheLevel fill range exceeds the buffer");
    }

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];
    collect_pages(&resource, &mut frames, &mut records)?;

    let mut cursor = offset;
    let mut remaining = length;
    while remaining != 0 {
        let page_index = (cursor / PAGE_SIZE) as usize;
        let page_offset = (cursor % PAGE_SIZE) as usize;
        let chunk = core::cmp::min(remaining, PAGE_SIZE - page_offset as u64) as usize;
        if chunk & 3 != 0 {
            return Err("TheLevel fill crossed a non-u32 page boundary");
        }
        let page = hhdm::phys_to_virt(frames[page_index])
            .ok_or("TheLevel fill page is outside the HHDM")?;
        let destination = unsafe { page.add(page_offset).cast::<u32>() };
        for index in 0..(chunk / 4) {
            unsafe {
                core::ptr::write_volatile(destination.add(index), value);
            }
        }
        cursor += chunk as u64;
        remaining -= chunk as u64;
    }
    Ok(())
}

/// Copy a byte range between two CPU-owned TheLevel resources.
///
/// Copying is page-aware and supports overlapping ranges in the same buffer
/// with memmove semantics. A small fixed scratch buffer avoids heap use.
pub fn copy_range(
    source: u64,
    source_owner: u64,
    source_offset: u64,
    destination: u64,
    destination_owner: u64,
    destination_offset: u64,
    length: u64,
) -> Result<(), &'static str> {
    if length == 0 {
        return Err("TheLevel copy range is empty");
    }
    let (_, source_resource) = owned_resource(source, source_owner)?;
    let (_, destination_resource) = owned_resource(destination, destination_owner)?;
    if source_resource.state != ResourceState::CpuOwned
        || destination_resource.state != ResourceState::CpuOwned
    {
        return Err("TheLevel copy requires CPU-owned resources");
    }
    let source_end = source_offset
        .checked_add(length)
        .ok_or("TheLevel source range overflow")?;
    let destination_end = destination_offset
        .checked_add(length)
        .ok_or("TheLevel destination range overflow")?;
    if source_end > source_resource.byte_len || destination_end > destination_resource.byte_len {
        return Err("TheLevel copy range exceeds a buffer");
    }
    if source == destination
        && source_owner == destination_owner
        && source_offset == destination_offset
    {
        return Ok(());
    }

    let mut source_frames = [0u64; MAX_RESOURCE_PAGES];
    let mut destination_frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];
    collect_pages(&source_resource, &mut source_frames, &mut records)?;
    collect_pages(&destination_resource, &mut destination_frames, &mut records)?;

    let backwards = source == destination
        && source_owner == destination_owner
        && destination_offset > source_offset
        && destination_offset < source_end;
    let mut scratch = [0u8; 256];

    if backwards {
        let mut src_end = source_end;
        let mut dst_end = destination_end;
        let mut remaining = length;
        while remaining != 0 {
            let src_last = src_end - 1;
            let dst_last = dst_end - 1;
            let src_page_index = (src_last / PAGE_SIZE) as usize;
            let dst_page_index = (dst_last / PAGE_SIZE) as usize;
            let src_end_in_page = (src_last % PAGE_SIZE) + 1;
            let dst_end_in_page = (dst_last % PAGE_SIZE) + 1;
            let chunk = core::cmp::min(
                remaining,
                core::cmp::min(256, core::cmp::min(src_end_in_page, dst_end_in_page)),
            ) as usize;
            let src_start = src_end - chunk as u64;
            let dst_start = dst_end - chunk as u64;
            let src_page = hhdm::phys_to_virt(source_frames[src_page_index])
                .ok_or("TheLevel source page is outside the HHDM")?;
            let dst_page = hhdm::phys_to_virt(destination_frames[dst_page_index])
                .ok_or("TheLevel destination page is outside the HHDM")?;
            unsafe {
                core::ptr::copy_nonoverlapping(
                    src_page.add((src_start % PAGE_SIZE) as usize),
                    scratch.as_mut_ptr(),
                    chunk,
                );
                core::ptr::copy_nonoverlapping(
                    scratch.as_ptr(),
                    dst_page.add((dst_start % PAGE_SIZE) as usize),
                    chunk,
                );
            }
            src_end -= chunk as u64;
            dst_end -= chunk as u64;
            remaining -= chunk as u64;
        }
    } else {
        let mut src_cursor = source_offset;
        let mut dst_cursor = destination_offset;
        let mut remaining = length;
        while remaining != 0 {
            let src_page_index = (src_cursor / PAGE_SIZE) as usize;
            let dst_page_index = (dst_cursor / PAGE_SIZE) as usize;
            let src_in_page = (src_cursor % PAGE_SIZE) as usize;
            let dst_in_page = (dst_cursor % PAGE_SIZE) as usize;
            let src_available = PAGE_SIZE as usize - src_in_page;
            let dst_available = PAGE_SIZE as usize - dst_in_page;
            let chunk = core::cmp::min(
                remaining as usize,
                core::cmp::min(256, core::cmp::min(src_available, dst_available)),
            );
            let src_page = hhdm::phys_to_virt(source_frames[src_page_index])
                .ok_or("TheLevel source page is outside the HHDM")?;
            let dst_page = hhdm::phys_to_virt(destination_frames[dst_page_index])
                .ok_or("TheLevel destination page is outside the HHDM")?;
            unsafe {
                core::ptr::copy_nonoverlapping(
                    src_page.add(src_in_page),
                    scratch.as_mut_ptr(),
                    chunk,
                );
                core::ptr::copy_nonoverlapping(scratch.as_ptr(), dst_page.add(dst_in_page), chunk);
            }
            src_cursor += chunk as u64;
            dst_cursor += chunk as u64;
            remaining -= chunk as u64;
        }
    }
    Ok(())
}

/// Pin a CPU-owned resource while a device resource references its pages.
/// The returned page count is stable until the matching unpin operation.
/// A pin prevents free() and process-owner teardown from reclaiming the pages.
pub fn pin_for_device(handle: u64, owner_pid: u64) -> Result<usize, &'static str> {
    let (slot, mut resource) = owned_resource(handle, owner_pid)?;

    if resource.state != ResourceState::CpuOwned {
        return Err("Only CPU-owned TheLevel resources can be pinned");
    }
    if resource.device_pins == u16::MAX {
        return Err("TheLevel device pin count overflow");
    }

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];
    collect_pages(&resource, &mut frames, &mut records)?;

    resource.device_pins += 1;
    write_slot(slot, resource);
    Ok(resource.page_count as usize)
}

/// Return a physical page from a pinned resource to trusted kernel backend code.
/// The caller must not expose this address to a process or retain it after unpin.
pub fn pinned_page(handle: u64, owner_pid: u64, page_index: usize) -> Result<u64, &'static str> {
    let (_, resource) = owned_resource(handle, owner_pid)?;
    if resource.device_pins == 0 || resource.state != ResourceState::CpuOwned {
        return Err("TheLevel resource is not pinned for device backing");
    }
    if page_index >= resource.page_count as usize {
        return Err("TheLevel pinned page index is out of range");
    }

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];
    collect_pages(&resource, &mut frames, &mut records)?;
    Ok(frames[page_index])
}

/// Release one persistent device-backing pin after the backend has detached
/// the resource or has otherwise proven that the device can no longer access it.
pub fn unpin_from_device(handle: u64, owner_pid: u64) -> Result<(), &'static str> {
    let (slot, mut resource) = owned_resource(handle, owner_pid)?;
    if resource.device_pins == 0 {
        return Err("TheLevel resource has no device pin to release");
    }
    resource.device_pins -= 1;
    write_slot(slot, resource);
    Ok(())
}

/// Return one physical page to a trusted kernel device backend.
/// User processes must never receive this value.
#[allow(dead_code)] // Used by the generic DeviceBackend transition path when a backend is connected.
pub fn device_page(handle: u64, owner_pid: u64, page_index: usize) -> Result<u64, &'static str> {
    let (_, resource) = owned_resource(handle, owner_pid)?;

    if resource.state != ResourceState::DeviceOwned {
        return Err("TheLevel buffer is not device-owned");
    }

    if page_index >= resource.page_count as usize {
        return Err("TheLevel page index is out of range");
    }

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];
    collect_pages(&resource, &mut frames, &mut records)?;

    Ok(frames[page_index])
}

/// Transfer a CPU-owned resource to a device backend.
#[allow(dead_code)] // Retained until the generic backend contract replaces direct VirtIO pinning.
pub fn transition_to_device<B: DeviceBackend>(
    handle: u64,
    owner_pid: u64,
    backend: &mut B,
) -> Result<(), B::Error> {
    let (slot, mut resource) =
        owned_resource(handle, owner_pid).expect("invalid TheLevel device transition");

    assert!(resource.state == ResourceState::CpuOwned);
    resource.state = ResourceState::PreparingDevice;
    write_slot(slot, resource);

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];

    if collect_pages(&resource, &mut frames, &mut records).is_err() {
        resource.state = ResourceState::CpuOwned;
        write_slot(slot, resource);
        panic!("TheLevel page ownership chain is corrupt");
    }

    match backend.sync_for_device(&frames[..resource.page_count as usize], resource.byte_len) {
        Ok(()) => {
            resource.state = ResourceState::DeviceOwned;
            write_slot(slot, resource);
            Ok(())
        }
        Err(error) => {
            resource.state = ResourceState::CpuOwned;
            write_slot(slot, resource);
            Err(error)
        }
    }
}

/// Wait for device completion and return a resource to CPU ownership.
#[allow(dead_code)] // Retained until the generic backend contract replaces direct VirtIO pinning.
pub fn transition_to_cpu<B: DeviceBackend>(
    handle: u64,
    owner_pid: u64,
    backend: &mut B,
) -> Result<(), B::Error> {
    let (slot, mut resource) =
        owned_resource(handle, owner_pid).expect("invalid TheLevel CPU transition");

    assert!(resource.state == ResourceState::DeviceOwned);
    resource.state = ResourceState::ReturningCpu;
    write_slot(slot, resource);

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];

    if collect_pages(&resource, &mut frames, &mut records).is_err() {
        resource.state = ResourceState::DeviceOwned;
        write_slot(slot, resource);
        panic!("TheLevel page ownership chain is corrupt");
    }

    let pages = &frames[..resource.page_count as usize];

    if let Err(error) = backend.wait_for_device(pages, resource.byte_len) {
        resource.state = ResourceState::DeviceOwned;
        write_slot(slot, resource);
        return Err(error);
    }

    if let Err(error) = backend.sync_for_cpu(pages, resource.byte_len) {
        resource.state = ResourceState::DeviceOwned;
        write_slot(slot, resource);
        return Err(error);
    }

    resource.state = ResourceState::CpuOwned;
    write_slot(slot, resource);
    Ok(())
}

/// Release one CPU-owned resource and return all its pages to the PMM.
pub fn free(handle: u64, owner_pid: u64) -> Result<(), &'static str> {
    let (slot, resource) = owned_resource(handle, owner_pid)?;

    if resource.state != ResourceState::CpuOwned || resource.device_pins != 0 {
        return Err("Cannot free a resource while a device may access it");
    }

    let mut frames = [0u64; MAX_RESOURCE_PAGES];
    let mut records = [NONE; MAX_RESOURCE_PAGES];
    collect_pages(&resource, &mut frames, &mut records)?;

    let count = resource.page_count as usize;
    memory::free_frames(&frames[..count])?;

    for &record in &records[..count] {
        ownership::release(record)?;
    }

    write_slot(
        slot,
        Resource {
            generation: resource.generation,
            ..Resource::EMPTY
        },
    );

    Ok(())
}

/// Release every resource owned by a process.
///
/// This must run with interrupts disabled and before its PCB is reaped.
/// Device-owned resources prevent process teardown until completion.
pub fn release_owner(owner_pid: u64) -> Result<(), &'static str> {
    require_context()?;

    if owner_pid == 0 {
        return Err("Invalid TheLevel process owner");
    }

    for slot in 0..MAX_RESOURCES {
        let resource = read_slot(slot);
        if resource.active && resource.owner_pid == owner_pid {
            if resource.state != ResourceState::CpuOwned || resource.device_pins != 0 {
                return Err("Process still owns a device-active TheLevel buffer");
            }
        }
    }

    loop {
        let mut found = None;

        for slot in 0..MAX_RESOURCES {
            let resource = read_slot(slot);
            if resource.active && resource.owner_pid == owner_pid {
                found = Some(encode_handle(slot, resource.generation));
                break;
            }
        }

        match found {
            Some(handle) => free(handle, owner_pid)?,
            None => return Ok(()),
        }
    }
}

/// Number of currently allocated resources.
pub fn active_count() -> Result<usize, &'static str> {
    require_context()?;

    let mut count = 0;
    for slot in 0..MAX_RESOURCES {
        if read_slot(slot).active {
            count += 1;
        }
    }
    Ok(count)
}

/// Exercise the real PMM-backed resource lifecycle.
pub fn test() -> Result<(), &'static str> {
    let owner = u64::MAX - 1;
    let handle = allocate(owner, PAGE_SIZE + 1)?;

    if buffer_len(handle, owner)? != PAGE_SIZE + 1 {
        return Err("TheLevel buffer length verification failed");
    }

    validate_range(handle, owner, 0, PAGE_SIZE + 1, true)?;

    if validate_range(handle, owner, PAGE_SIZE, 2, false).is_ok() {
        return Err("TheLevel accepted an out-of-bounds range");
    }

    if validate_range(handle, owner + 1, 0, 1, false).is_ok() {
        return Err("TheLevel accepted access by a different process");
    }

    let first = {
        let (slot, resource) = owned_resource(handle, owner)?;
        let _ = slot;
        let mut frames = [0u64; MAX_RESOURCE_PAGES];
        let mut records = [NONE; MAX_RESOURCE_PAGES];
        collect_pages(&resource, &mut frames, &mut records)?;
        frames[0]
    };

    let second = {
        let (slot, resource) = owned_resource(handle, owner)?;
        let _ = slot;
        let mut frames = [0u64; MAX_RESOURCE_PAGES];
        let mut records = [NONE; MAX_RESOURCE_PAGES];
        collect_pages(&resource, &mut frames, &mut records)?;
        frames[1]
    };

    if first == 0
        || second == 0
        || first & (PAGE_SIZE - 1) != 0
        || second & (PAGE_SIZE - 1) != 0
        || first == second
    {
        return Err("TheLevel physical page chain verification failed");
    }

    let pinned_pages = pin_for_device(handle, owner)?;
    if pinned_pages != 2 || pinned_page(handle, owner, 0)? != first {
        return Err("TheLevel device pin/page lookup verification failed");
    }
    if free(handle, owner).is_ok() {
        return Err("TheLevel freed a resource while device-pinned");
    }
    if release_owner(owner).is_ok() {
        return Err("TheLevel released an owner while device-pinned");
    }
    unpin_from_device(handle, owner)?;

    free(handle, owner)?;

    if buffer_len(handle, owner).is_ok() {
        return Err("TheLevel accepted a stale handle after release");
    }

    let replacement = allocate(owner, 64)?;
    if replacement == handle {
        return Err("TheLevel reused a stale generation handle");
    }
    free(replacement, owner)?;

    let source_buffer = allocate(owner, 32)?;
    let destination_buffer = allocate(owner, 32)?;
    fill_range(source_buffer, owner, 0, 16, 0x1122_3344)?;
    copy_range(source_buffer, owner, 0, destination_buffer, owner, 0, 16)?;
    copy_range(
        destination_buffer,
        owner,
        0,
        destination_buffer,
        owner,
        4,
        12,
    )?;

    let destination_frame = {
        let (_, resource) = owned_resource(destination_buffer, owner)?;
        let mut frames = [0u64; MAX_RESOURCE_PAGES];
        let mut records = [NONE; MAX_RESOURCE_PAGES];
        collect_pages(&resource, &mut frames, &mut records)?;
        frames[0]
    };
    let destination_page = hhdm::phys_to_virt(destination_frame)
        .ok_or("TheLevel copy test page is outside the HHDM")?;
    let copied = unsafe { core::ptr::read_volatile(destination_page.add(4).cast::<u32>()) };
    if copied != 0x1122_3344 {
        return Err("TheLevel fill/copy or overlapping memmove verification failed");
    }
    if copy_range(source_buffer, owner + 1, 0, destination_buffer, owner, 0, 4).is_ok() {
        return Err("TheLevel copy accepted a foreign source owner");
    }
    free(source_buffer, owner)?;
    free(destination_buffer, owner)?;

    Ok(())
}
