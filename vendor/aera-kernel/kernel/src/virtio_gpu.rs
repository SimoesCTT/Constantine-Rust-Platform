//! Modern VirtIO-GPU PCI transport initialization.
//!
//! Maps device capability regions, negotiates VERSION_1, configures split
//! virtqueues, and submits the initial GET_DISPLAY_INFO control command.

use crate::{hhdm, kprintln, memory, pci, vm};
use pci::{VirtioGpuCapabilities, VirtioRegion};

use core::sync::atomic::{compiler_fence, fence, AtomicU64, Ordering};

const MMIO_BASE: u64 = 0xffff_a000_0000_0000;
const SLOT_STRIDE: u64 = 0x0200_0000;
const COMMON_CONFIG_MINIMUM: u32 = 0x38;

const STATUS_ACKNOWLEDGE: u8 = 1 << 0;
const STATUS_DRIVER: u8 = 1 << 1;
const STATUS_DRIVER_OK: u8 = 1 << 2;
const STATUS_FEATURES_OK: u8 = 1 << 3;
const STATUS_FAILED: u8 = 1 << 7;

const VIRTIO_F_VERSION_1: u32 = 1 << 0;
const RESET_POLL_LIMIT: usize = 100_000;
const COMPLETION_POLL_LIMIT: usize = 10_000_000;
const GPU_CMD_GET_DISPLAY_INFO: u32 = 0x0100;
const GPU_CMD_RESOURCE_CREATE_2D: u32 = 0x0101;
const GPU_CMD_SET_SCANOUT: u32 = 0x0103;
const GPU_CMD_RESOURCE_FLUSH: u32 = 0x0104;
const GPU_CMD_TRANSFER_TO_HOST_2D: u32 = 0x0105;
const GPU_CMD_RESOURCE_ATTACH_BACKING: u32 = 0x0106;
const GPU_CMD_RESOURCE_DETACH_BACKING: u32 = 0x0107;
const GPU_CMD_RESOURCE_UNREF: u32 = 0x0102;
const GPU_RESP_OK_NODATA: u32 = 0x1100;
const GPU_RESP_OK_DISPLAY_INFO: u32 = 0x1101;
const GPU_RESP_ERR_UNSPEC: u32 = 0x1200;
const GPU_DISPLAY_INFO_RESPONSE_BYTES: usize = 24 + 16 * 24;
const GPU_NODATA_RESPONSE_BYTES: usize = 24;
const GPU_RESOURCE_ID: u32 = 1;
const GPU_RESOURCE_WIDTH: u32 = 640;
const GPU_RESOURCE_HEIGHT: u32 = 400;
const GPU_RESOURCE_PITCH: u32 = GPU_RESOURCE_WIDTH * 4;
const GPU_RESOURCE_BYTES: u64 = GPU_RESOURCE_PITCH as u64 * GPU_RESOURCE_HEIGHT as u64;
const GPU_RESOURCE_OWNER: u64 = u64::MAX - 2;
const MAX_COPPER_BATCH_BYTES: u64 = 4 * 1024 * 1024;

/// Validate the complete TheLevel/VirtIO-GPU surface layout before allocating
/// or pinning pages. The current transport sends one contiguous attach-backing
/// request in a single 4 KiB DMA page, so the wire-format limit is 254 pages.
fn checked_gpu_surface_layout(width: u32, height: u32) -> Result<(u32, u64, usize), &'static str> {
    if width == 0 || height == 0 || width > 4096 || height > 4096 {
        return Err("GPU surface dimensions are outside supported bounds");
    }
    let pitch = width.checked_mul(4).ok_or("GPU surface pitch overflow")?;
    let byte_len = (pitch as u64)
        .checked_mul(height as u64)
        .ok_or("GPU surface byte length overflow")?;
    if byte_len > crate::thelevel_resources::MAX_BUFFER_BYTES {
        return Err("GPU surface exceeds TheLevel backing limit");
    }
    let rounded = byte_len
        .checked_add(4095)
        .ok_or("GPU surface page rounding overflow")?;
    let page_count = (rounded / 4096) as usize;
    let request_length = 24usize
        .checked_add(8)
        .and_then(|base| {
            page_count
                .checked_mul(16)
                .and_then(|entries| base.checked_add(entries))
        })
        .ok_or("GPU attach-backing request length overflow")?;
    if page_count == 0 || request_length > 4096 || page_count > 254 {
        return Err("GPU surface exceeds the single-page attach request limit");
    }
    Ok((pitch, byte_len, page_count))
}
static NEXT_COPPER_FENCE: AtomicU64 = AtomicU64::new(1);

fn allocate_copper_fence() -> Result<u64, &'static str> {
    loop {
        let current = NEXT_COPPER_FENCE.load(Ordering::SeqCst);
        if current == 0 || current == u64::MAX {
            return Err("CopperList fence identifier space exhausted");
        }
        if NEXT_COPPER_FENCE
            .compare_exchange(current, current + 1, Ordering::SeqCst, Ordering::Relaxed)
            .is_ok()
        {
            return Ok(current);
        }
    }
}

const DESC_F_NEXT: u16 = 1;
const DESC_F_WRITE: u16 = 2;

#[derive(Clone, Copy)]
struct MappedRegion {
    virtual_base: u64,
    access_address: u64,
    physical_address: u64,
    length: u64,
}

#[derive(Clone, Copy, Debug)]
pub struct DmaPage {
    pub physical_address: u64,
    pub virtual_address: u64,
}

#[derive(Clone, Copy, Debug)]
pub struct QueueMemory {
    pub descriptor: DmaPage,
    pub available: DmaPage,
    pub used: DmaPage,
}

#[derive(Clone, Copy, Debug)]
pub struct VirtioGpuTransport {
    pub pci_device: pci::PciDevice,
    pub common_config: u64,
    pub notify_config: u64,
    pub notify_multiplier: u32,
    pub notify_length: u64,
    pub control_queue_size: u16,
    pub control_notify_offset: u16,
    pub cursor_queue_size: u16,
    pub cursor_notify_offset: u16,
    pub queue_memory: [QueueMemory; 2],
    pub request_dma: DmaPage,
    pub response_dma: DmaPage,
    pub control_avail_index: u16,
    pub control_used_index: u16,
    pub control_queue_ready: bool,
    pub control_busy: bool,
    pub quarantined: bool,
    pub gpu_resource_id: u32,
    pub gpu_resource_handle: u64,
    pub gpu_resource_active: bool,
    pub last_used_id: u32,
    pub last_used_length: u32,
    pub last_response_type: u32,
    pub negotiated_features: u64,
}

// AERA is currently single-core with interrupts disabled.
// This value is copied using volatile pointer access; no reference to the
// mutable static escapes. SMP synchronization must be added before AP startup.
static mut TRANSPORT: Option<VirtioGpuTransport> = None;

// Kernel-owned graphics resource registry. GPU resource IDs are never exposed
// to Ring-3; callers use generation-tagged handles and PID ownership. The
// current transport is single-core/interrupts-disabled, so volatile table
// access follows the same execution contract as TheLevel.
const MAX_GPU_RESOURCES: usize = 16;
const GPU_RESOURCE_STATE_FREE: u8 = 0;
const GPU_RESOURCE_STATE_READY: u8 = 1;
const GPU_RESOURCE_STATE_QUARANTINED: u8 = 2;

#[derive(Clone, Copy)]
struct GpuResourceEntry {
    generation: u32,
    owner_pid: u64,
    device_id: u32,
    width: u32,
    height: u32,
    pitch: u32,
    backing_handle: u64,
    scanout_id: u32,
    state: u8,
}

impl GpuResourceEntry {
    const EMPTY: Self = Self {
        generation: 0,
        owner_pid: 0,
        device_id: 0,
        width: 0,
        height: 0,
        pitch: 0,
        backing_handle: 0,
        scanout_id: u32::MAX,
        state: GPU_RESOURCE_STATE_FREE,
    };
}

static mut GPU_RESOURCES: [GpuResourceEntry; MAX_GPU_RESOURCES] =
    [GpuResourceEntry::EMPTY; MAX_GPU_RESOURCES];
static mut NEXT_GPU_DEVICE_ID: u32 = 2;
static mut PRIMARY_GPU_REGISTRY_HANDLE: u64 = 0;

fn gpu_entry(slot: usize) -> GpuResourceEntry {
    unsafe {
        core::ptr::read_volatile(
            core::ptr::addr_of!(GPU_RESOURCES)
                .cast::<GpuResourceEntry>()
                .add(slot),
        )
    }
}

fn set_gpu_entry(slot: usize, entry: GpuResourceEntry) {
    unsafe {
        core::ptr::write_volatile(
            core::ptr::addr_of_mut!(GPU_RESOURCES)
                .cast::<GpuResourceEntry>()
                .add(slot),
            entry,
        )
    }
}

fn gpu_handle(slot: usize, generation: u32) -> u64 {
    ((generation as u64) << 32) | (slot as u64 + 1)
}

fn decode_gpu_handle(handle: u64) -> Result<(usize, u32), &'static str> {
    let slot_word = handle as u32;
    let generation = (handle >> 32) as u32;
    if slot_word == 0 || generation == 0 {
        return Err("Invalid AERA GPU resource handle");
    }
    let slot = (slot_word - 1) as usize;
    if slot >= MAX_GPU_RESOURCES {
        return Err("AERA GPU resource slot is out of range");
    }
    Ok((slot, generation))
}

fn lookup_gpu_resource(
    handle: u64,
    owner_pid: u64,
) -> Result<(usize, GpuResourceEntry), &'static str> {
    if owner_pid == 0 {
        return Err("Invalid GPU resource owner");
    }
    let (slot, generation) = decode_gpu_handle(handle)?;
    let entry = gpu_entry(slot);
    if entry.state == GPU_RESOURCE_STATE_FREE || entry.generation != generation {
        return Err("Stale or inactive AERA GPU resource handle");
    }
    if entry.owner_pid != owner_pid {
        return Err("AERA GPU resource belongs to another process");
    }
    if entry.state != GPU_RESOURCE_STATE_READY {
        return Err("AERA GPU resource is quarantined");
    }
    Ok((slot, entry))
}

fn reserve_gpu_resource(
    owner_pid: u64,
    device_id: u32,
    width: u32,
    height: u32,
    backing_handle: u64,
    state: u8,
) -> Result<u64, &'static str> {
    let slot = (0..MAX_GPU_RESOURCES)
        .find(|&index| gpu_entry(index).state == GPU_RESOURCE_STATE_FREE)
        .ok_or("AERA GPU resource table is full")?;
    let old = gpu_entry(slot);
    let mut generation = old.generation.wrapping_add(1) & 0x7fff_ffff;
    if generation == 0 {
        generation = 1;
    }
    let pitch = width.checked_mul(4).ok_or("GPU surface pitch overflow")?;
    set_gpu_entry(
        slot,
        GpuResourceEntry {
            generation,
            owner_pid,
            device_id,
            width,
            height,
            pitch,
            backing_handle,
            scanout_id: u32::MAX,
            state,
        },
    );
    Ok(gpu_handle(slot, generation))
}

fn allocate_gpu_device_id() -> Result<u32, &'static str> {
    unsafe {
        let id = NEXT_GPU_DEVICE_ID;
        if id == 0 || id == u32::MAX {
            return Err("VirtIO-GPU resource ID space exhausted");
        }
        NEXT_GPU_DEVICE_ID = id + 1;
        Ok(id)
    }
}

fn quarantine_all_gpu_resources() {
    for slot in 0..MAX_GPU_RESOURCES {
        let mut entry = gpu_entry(slot);
        if entry.state != GPU_RESOURCE_STATE_FREE {
            entry.state = GPU_RESOURCE_STATE_QUARANTINED;
            set_gpu_entry(slot, entry);
        }
    }
}

fn register_primary_gpu_resource(backing_handle: u64) -> Result<u64, &'static str> {
    let handle = reserve_gpu_resource(
        GPU_RESOURCE_OWNER,
        GPU_RESOURCE_ID,
        GPU_RESOURCE_WIDTH,
        GPU_RESOURCE_HEIGHT,
        backing_handle,
        GPU_RESOURCE_STATE_READY,
    )?;
    unsafe {
        core::ptr::write_volatile(core::ptr::addr_of_mut!(PRIMARY_GPU_REGISTRY_HANDLE), handle);
    }
    Ok(handle)
}

/// Return a small snapshot for diagnostics and kernel graphics services.
/// No physical address or VirtIO resource ID is returned to user mode.
pub fn graphics_resource_info(
    handle: u64,
    owner_pid: u64,
) -> Result<(u32, u32, u32), &'static str> {
    let (_, entry) = lookup_gpu_resource(handle, owner_pid)?;
    Ok((entry.width, entry.height, entry.pitch))
}

fn attach_thelevel_backing(
    transport: &mut VirtioGpuTransport,
    device_id: u32,
    backing: u64,
    owner_pid: u64,
    page_count: usize,
) -> Result<(), &'static str> {
    if page_count == 0
        || 8usize
            .checked_add(page_count * 16)
            .filter(|&n| n + 24 <= 4096)
            .is_none()
    {
        // The GPU resource has already been created. Keep the pin even though
        // the attach request cannot be represented; the caller quarantines it.
        return Err("GPU backing page list exceeds the request DMA page");
    }
    unsafe {
        request_write_u32(transport.request_dma.virtual_address, 0, device_id);
        request_write_u32(transport.request_dma.virtual_address, 4, page_count as u32);
        for index in 0..page_count {
            let physical = crate::thelevel_resources::pinned_page(backing, owner_pid, index)?;
            if physical == 0 || physical & 0xfff != 0 || physical >= (1u64 << 52) {
                return Err("TheLevel page has an invalid GPU DMA address");
            }
            let base = 8 + index * 16;
            request_write_u64(transport.request_dma.virtual_address, base, physical);
            request_write_u32(transport.request_dma.virtual_address, base + 8, 4096);
            request_write_u32(transport.request_dma.virtual_address, base + 12, 0);
        }
    }
    submit_control_command(
        transport,
        GPU_CMD_RESOURCE_ATTACH_BACKING,
        8 + page_count * 16,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    Ok(())
}

/// Create a process-owned 2D GPU surface whose backing pages are allocated by
/// TheLevel and pinned until a validated detach + unref sequence completes.
/// Returns (opaque GPU surface handle, opaque TheLevel pixel-buffer handle).
pub fn create_surface(owner_pid: u64, width: u32, height: u32) -> Result<(u64, u64), &'static str> {
    if owner_pid == 0 || owner_pid == GPU_RESOURCE_OWNER {
        return Err("Invalid process owner for GPU surface");
    }
    if !crate::capability::allows(owner_pid, abi::CapRights::GRAPHICS_SUBMIT) {
        return Err("Process lacks GRAPHICS_SUBMIT capability");
    }
    let (_pitch, byte_len, expected_page_count) = checked_gpu_surface_layout(width, height)?;
    let mut transport = transport_state().ok_or("VirtIO-GPU transport unavailable")?;
    if transport.quarantined || !transport.control_queue_ready || !transport.gpu_resource_active {
        return Err("VirtIO-GPU transport or primary graphics service is not ready");
    }
    let backing = crate::thelevel_resources::allocate(owner_pid, byte_len)?;
    let page_count = match crate::thelevel_resources::pin_for_device(backing, owner_pid) {
        Ok(count) => count,
        Err(error) => {
            let _ = crate::thelevel_resources::free(backing, owner_pid);
            return Err(error);
        }
    };
    if page_count != expected_page_count {
        let _ = crate::thelevel_resources::unpin_from_device(backing, owner_pid);
        let _ = crate::thelevel_resources::free(backing, owner_pid);
        return Err("TheLevel page count disagrees with validated GPU surface layout");
    }
    let device_id = match allocate_gpu_device_id() {
        Ok(id) => id,
        Err(error) => {
            let _ = crate::thelevel_resources::unpin_from_device(backing, owner_pid);
            let _ = crate::thelevel_resources::free(backing, owner_pid);
            return Err(error);
        }
    };
    let handle = match reserve_gpu_resource(
        owner_pid,
        device_id,
        width,
        height,
        backing,
        GPU_RESOURCE_STATE_QUARANTINED,
    ) {
        Ok(handle) => handle,
        Err(error) => {
            let _ = crate::thelevel_resources::unpin_from_device(backing, owner_pid);
            let _ = crate::thelevel_resources::free(backing, owner_pid);
            return Err(error);
        }
    };

    // From the first CREATE command onward, any uncertain outcome is retained
    // as QUARANTINED. Never free backing the device might still reference.
    unsafe {
        request_write_u32(transport.request_dma.virtual_address, 0, device_id);
        request_write_u32(transport.request_dma.virtual_address, 4, 1); // B8G8R8A8_UNORM
        request_write_u32(transport.request_dma.virtual_address, 8, width);
        request_write_u32(transport.request_dma.virtual_address, 12, height);
    }
    if submit_control_command(
        &mut transport,
        GPU_CMD_RESOURCE_CREATE_2D,
        16,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )
    .is_err()
    {
        store_transport(transport);
        return Err("GPU surface creation failed; backing quarantined");
    }
    if attach_thelevel_backing(&mut transport, device_id, backing, owner_pid, page_count).is_err() {
        store_transport(transport);
        return Err("GPU surface attachment failed; backing quarantined");
    }
    let (slot, mut entry) = decode_gpu_handle(handle).and_then(|(slot, generation)| {
        let entry = gpu_entry(slot);
        if entry.generation != generation || entry.owner_pid != owner_pid {
            Err("GPU surface registry changed during creation")
        } else {
            Ok((slot, entry))
        }
    })?;
    entry.state = GPU_RESOURCE_STATE_READY;
    set_gpu_entry(slot, entry);
    store_transport(transport);
    kprintln!(
        "[GPU-RESOURCES] Created process surface id={} {}x{} owner={}",
        device_id,
        width,
        height,
        owner_pid
    );
    Ok((handle, backing))
}

/// Bind a process-owned surface to scanout zero and present its own pinned
/// TheLevel pages directly. This is a zero-staging-copy GPU path.
pub fn present_surface(handle: u64, owner_pid: u64) -> Result<(), &'static str> {
    if owner_pid != GPU_RESOURCE_OWNER
        && !crate::capability::allows(owner_pid, abi::CapRights::GRAPHICS_SUBMIT)
    {
        return Err("Process lacks GRAPHICS_SUBMIT capability");
    }
    let (slot, entry) = lookup_gpu_resource(handle, owner_pid)?;
    let mut transport = transport_state().ok_or("VirtIO-GPU transport unavailable")?;
    if transport.quarantined || !transport.control_queue_ready || !transport.gpu_resource_active {
        return Err("VirtIO-GPU transport or primary graphics service is not ready");
    }
    // SET_SCANOUT: rectangle, scanout_id, resource_id.
    unsafe {
        request_write_u32(transport.request_dma.virtual_address, 0, 0);
        request_write_u32(transport.request_dma.virtual_address, 4, 0);
        request_write_u32(transport.request_dma.virtual_address, 8, entry.width);
        request_write_u32(transport.request_dma.virtual_address, 12, entry.height);
        request_write_u32(transport.request_dma.virtual_address, 16, 0);
        request_write_u32(transport.request_dma.virtual_address, 20, entry.device_id);
    }
    submit_control_command(
        &mut transport,
        GPU_CMD_SET_SCANOUT,
        24,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    // Record scanout ownership immediately after the device acknowledges the
    // binding; later transfer/flush failure must not permit unsafe destruction.
    for index in 0..MAX_GPU_RESOURCES {
        let mut candidate = gpu_entry(index);
        if candidate.state == GPU_RESOURCE_STATE_READY && candidate.scanout_id == 0 {
            candidate.scanout_id = u32::MAX;
            set_gpu_entry(index, candidate);
        }
    }
    let mut bound = gpu_entry(slot);
    bound.scanout_id = 0;
    set_gpu_entry(slot, bound);
    compiler_fence(Ordering::SeqCst);
    fence(Ordering::SeqCst);
    write_transfer_to_host_request(
        transport.request_dma.virtual_address,
        entry.device_id,
        entry.width,
        entry.height,
    );
    submit_control_command(
        &mut transport,
        GPU_CMD_TRANSFER_TO_HOST_2D,
        32,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    write_resource_flush_request(
        transport.request_dma.virtual_address,
        entry.device_id,
        entry.width,
        entry.height,
    );
    submit_control_command(
        &mut transport,
        GPU_CMD_RESOURCE_FLUSH,
        24,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    store_transport(transport);
    Ok(())
}

/// Unbind a surface from scanout zero. The software ownership record is
/// cleared only after the device acknowledges SET_SCANOUT(resource_id=0).
pub fn unpresent_surface(handle: u64, owner_pid: u64) -> Result<(), &'static str> {
    let (slot, entry) = lookup_gpu_resource(handle, owner_pid)?;
    if entry.scanout_id != 0 {
        return Err("GPU surface is not bound to scanout zero");
    }
    let mut transport = transport_state().ok_or("VirtIO-GPU transport unavailable")?;
    unsafe {
        request_write_u32(transport.request_dma.virtual_address, 0, 0);
        request_write_u32(transport.request_dma.virtual_address, 4, 0);
        request_write_u32(transport.request_dma.virtual_address, 8, 0);
        request_write_u32(transport.request_dma.virtual_address, 12, 0);
        request_write_u32(transport.request_dma.virtual_address, 16, 0);
        request_write_u32(transport.request_dma.virtual_address, 20, 0);
    }
    submit_control_command(
        &mut transport,
        GPU_CMD_SET_SCANOUT,
        24,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    let mut updated = gpu_entry(slot);
    updated.scanout_id = u32::MAX;
    set_gpu_entry(slot, updated);
    store_transport(transport);
    Ok(())
}

/// Destroy a process-owned surface. If it currently occupies scanout zero,
/// restore the persistent kernel-owned primary surface before reclaiming the
/// user backing. Reclamation follows validated detach and unref completions.
pub fn destroy_surface(handle: u64, owner_pid: u64) -> Result<(), &'static str> {
    let (slot, mut entry) = lookup_gpu_resource(handle, owner_pid)?;
    if entry.scanout_id != u32::MAX {
        unpresent_surface(handle, owner_pid)?;
        entry = gpu_entry(slot);
        if entry.scanout_id != u32::MAX {
            return Err("GPU scanout unbind was not recorded");
        }
        // A user-owned surface may temporarily replace the single scanout.
        // Once it is destroyed, restore AERA's persistent primary surface
        // rather than leaving scanout zero unbound. The primary backing is
        // kernel-owned and remains pinned for the lifetime of the display.
        if owner_pid != GPU_RESOURCE_OWNER {
            let primary_handle = unsafe {
                core::ptr::read_volatile(core::ptr::addr_of!(PRIMARY_GPU_REGISTRY_HANDLE))
            };
            if primary_handle == 0 || primary_handle == handle {
                return Err("Primary GPU surface is unavailable for scanout restoration");
            }
            present_surface(primary_handle, GPU_RESOURCE_OWNER)?;
            kprintln!("[GPU-RESOURCES] Restored the persistent primary surface after process surface teardown.");
        }
    }
    let mut transport = transport_state().ok_or("VirtIO-GPU transport unavailable")?;
    if transport.quarantined || !transport.control_queue_ready {
        return Err("VirtIO-GPU transport is not ready");
    }
    write_resource_id_request(transport.request_dma.virtual_address, entry.device_id);
    if submit_control_command(
        &mut transport,
        GPU_CMD_RESOURCE_DETACH_BACKING,
        8,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )
    .is_err()
    {
        let mut retained = entry;
        retained.state = GPU_RESOURCE_STATE_QUARANTINED;
        set_gpu_entry(slot, retained);
        store_transport(transport);
        return Err("GPU detach failed; backing retained and quarantined");
    }
    write_resource_id_request(transport.request_dma.virtual_address, entry.device_id);
    if submit_control_command(
        &mut transport,
        GPU_CMD_RESOURCE_UNREF,
        8,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )
    .is_err()
    {
        let mut retained = entry;
        retained.state = GPU_RESOURCE_STATE_QUARANTINED;
        set_gpu_entry(slot, retained);
        store_transport(transport);
        return Err("GPU unref failed; backing retained and quarantined");
    }
    // The device no longer references this resource. Hide it from callers
    // before changing TheLevel pin state; any local cleanup failure is a safe
    // quarantine rather than a reusable partially-destroyed handle.
    let mut retired = entry;
    retired.state = GPU_RESOURCE_STATE_QUARANTINED;
    set_gpu_entry(slot, retired);
    crate::thelevel_resources::unpin_from_device(entry.backing_handle, owner_pid)?;
    crate::thelevel_resources::free(entry.backing_handle, owner_pid)?;
    retired.state = GPU_RESOURCE_STATE_FREE;
    retired.owner_pid = 0;
    retired.device_id = 0;
    retired.backing_handle = 0;
    retired.scanout_id = u32::MAX;
    set_gpu_entry(slot, retired);
    store_transport(transport);
    kprintln!(
        "[GPU-RESOURCES] Destroyed surface id={} owner={}",
        entry.device_id,
        owner_pid
    );
    Ok(())
}

/// Tear down every GPU surface owned by a process before TheLevel's generic
/// owner cleanup. Any uncertain device result aborts process reaping and keeps
/// the backing pinned rather than risking device use-after-free.
pub fn release_owner_surfaces(owner_pid: u64) -> Result<(), &'static str> {
    if owner_pid == 0 {
        return Err("Invalid GPU resource owner");
    }
    for slot in 0..MAX_GPU_RESOURCES {
        let entry = gpu_entry(slot);
        if entry.state == GPU_RESOURCE_STATE_FREE || entry.owner_pid != owner_pid {
            continue;
        }
        if entry.state != GPU_RESOURCE_STATE_READY {
            return Err("Process owns a quarantined GPU surface");
        }
        let handle = gpu_handle(slot, entry.generation);
        destroy_surface(handle, owner_pid)?;
    }
    for slot in 0..MAX_GPU_RESOURCES {
        let entry = gpu_entry(slot);
        if entry.state != GPU_RESOURCE_STATE_FREE && entry.owner_pid == owner_pid {
            return Err("GPU surface remained after process cleanup");
        }
    }
    Ok(())
}

fn lookup_gpu_surface_by_backing(backing: u64, owner_pid: u64) -> Result<u64, &'static str> {
    for slot in 0..MAX_GPU_RESOURCES {
        let entry = gpu_entry(slot);
        if entry.state == GPU_RESOURCE_STATE_READY
            && entry.owner_pid == owner_pid
            && entry.backing_handle == backing
        {
            return Ok(gpu_handle(slot, entry.generation));
        }
    }
    Err("No live GPU surface matches this process-owned backing handle")
}

pub fn present_surface_by_backing(backing: u64, owner_pid: u64) -> Result<(), &'static str> {
    let handle = lookup_gpu_surface_by_backing(backing, owner_pid)?;
    present_surface(handle, owner_pid)
}

pub fn destroy_surface_by_backing(backing: u64, owner_pid: u64) -> Result<(), &'static str> {
    let handle = lookup_gpu_surface_by_backing(backing, owner_pid)?;
    destroy_surface(handle, owner_pid)
}

pub fn transport_state() -> Option<VirtioGpuTransport> {
    unsafe { core::ptr::read_volatile(core::ptr::addr_of!(TRANSPORT)) }
}

fn map_region(region: VirtioRegion, slot: usize) -> Result<MappedRegion, &'static str> {
    let physical_address = region
        .bar_base
        .checked_add(region.offset as u64)
        .ok_or("VirtIO BAR address overflow")?;

    let length = region.length as u64;

    let virtual_base = MMIO_BASE
        .checked_add(
            SLOT_STRIDE
                .checked_mul(slot as u64)
                .ok_or("MMIO slot overflow")?,
        )
        .ok_or("MMIO virtual address overflow")?;

    // R15: independent debugcon boundaries around MMIO mapping and its
    // serial diagnostic. This distinguishes a VM mapping stall from a UART
    // print stall without inserting output into PCI CF8/CFC transactions.
    let (before_map, after_map, after_log) = match slot {
        0 => (b'0', b'1', b'2'), // common configuration
        1 => (b'3', b'4', b'5'), // notify configuration
        2 => (b'6', b'7', b'8'), // ISR configuration
        3 => (b'9', b'a', b'b'), // device configuration
        _ => (b'?', b'!', b'!'),
    };
    unsafe {
        crate::serial::debugcon_byte(before_map);
    }
    let access_result = vm::map_mmio_range(virtual_base, physical_address, length);
    unsafe {
        crate::serial::debugcon_byte(after_map);
    }
    let access_address = access_result?;

    kprintln!(
        "[VIRTIO-MMIO] BAR{} physical={:#018x} virtual={:#018x} length={:#x}",
        region.bar_index,
        physical_address,
        access_address,
        length
    );
    unsafe {
        crate::serial::debugcon_byte(after_log);
    }

    Ok(MappedRegion {
        virtual_base,
        access_address,
        physical_address,
        length,
    })
}

fn unmap_region(region: MappedRegion) {
    let _ = vm::unmap_mmio_range(region.virtual_base, region.physical_address, region.length);
}

fn rollback(mapped: &[Option<MappedRegion>; 4]) {
    for index in (0..mapped.len()).rev() {
        if let Some(region) = mapped[index] {
            unmap_region(region);
        }
    }
}

unsafe fn read_u8(base: u64, offset: usize) -> u8 {
    core::ptr::read_volatile((base as *const u8).add(offset))
}

unsafe fn read_u16(base: u64, offset: usize) -> u16 {
    core::ptr::read_volatile((base as *const u8).add(offset).cast::<u16>())
}

unsafe fn read_u32(base: u64, offset: usize) -> u32 {
    core::ptr::read_volatile((base as *const u8).add(offset).cast::<u32>())
}

unsafe fn write_u8(base: u64, offset: usize, value: u8) {
    core::ptr::write_volatile((base as *mut u8).add(offset), value);
}

unsafe fn write_u16(base: u64, offset: usize, value: u16) {
    core::ptr::write_volatile((base as *mut u8).add(offset).cast::<u16>(), value);
}

unsafe fn write_u32(base: u64, offset: usize, value: u32) {
    core::ptr::write_volatile((base as *mut u8).add(offset).cast::<u32>(), value);
}

unsafe fn read_u64(base: u64, offset: usize) -> u64 {
    let low = read_u32(base, offset) as u64;
    let high = read_u32(base, offset + 4) as u64;
    low | (high << 32)
}

unsafe fn write_u64(base: u64, offset: usize, value: u64) {
    write_u32(base, offset, value as u32);
    write_u32(base, offset + 4, (value >> 32) as u32);
}

fn mmio_ordering() {
    compiler_fence(Ordering::SeqCst);
    fence(Ordering::SeqCst);
    compiler_fence(Ordering::SeqCst);
}

unsafe fn mark_failed(common: u64) {
    let status = read_u8(common, 0x14);
    write_u8(common, 0x14, status | STATUS_FAILED);
    mmio_ordering();
}

fn negotiate_version_1(common: u64) -> Result<(u64, u16), &'static str> {
    unsafe {
        // Reset the device. The device must return status to zero.
        write_u8(common, 0x14, 0);
        mmio_ordering();

        let mut reset_complete = false;
        for _ in 0..RESET_POLL_LIMIT {
            if read_u8(common, 0x14) == 0 {
                reset_complete = true;
                break;
            }
            core::hint::spin_loop();
        }

        if !reset_complete {
            return Err("VirtIO device did not complete reset");
        }

        // Driver initialization status sequence.
        write_u8(common, 0x14, STATUS_ACKNOWLEDGE);
        mmio_ordering();

        write_u8(common, 0x14, STATUS_ACKNOWLEDGE | STATUS_DRIVER);
        mmio_ordering();

        // Read both 32-bit halves of the device feature bitmap.
        write_u32(common, 0x00, 0);
        mmio_ordering();
        let features_low = read_u32(common, 0x04);

        write_u32(common, 0x00, 1);
        mmio_ordering();
        let features_high = read_u32(common, 0x04);

        let device_features = ((features_high as u64) << 32) | features_low as u64;

        kprintln!(
            "[VIRTIO] Offered features after reset: {:#018x}",
            device_features
        );

        // VERSION_1 is feature bit 32, i.e. bit zero of feature word 1.
        if features_high & VIRTIO_F_VERSION_1 == 0 {
            mark_failed(common);
            return Err("VirtIO device does not offer VERSION_1");
        }

        // Negotiate only VERSION_1. All other driver feature bits remain zero.
        write_u32(common, 0x08, 0);
        write_u32(common, 0x0c, 0);

        write_u32(common, 0x08, 1);
        write_u32(common, 0x0c, VIRTIO_F_VERSION_1);
        mmio_ordering();

        let accepted_features = 1u64 << 32;

        let features_status = STATUS_ACKNOWLEDGE | STATUS_DRIVER | STATUS_FEATURES_OK;

        write_u8(common, 0x14, features_status);
        mmio_ordering();

        let verified_status = read_u8(common, 0x14);

        if verified_status & STATUS_FEATURES_OK == 0 {
            mark_failed(common);
            return Err("VirtIO device rejected negotiated features");
        }

        let queue_count = read_u16(common, 0x12);

        if queue_count == 0 {
            mark_failed(common);
            return Err("VirtIO device reports no available queues");
        }

        kprintln!(
            "[VIRTIO] VERSION_1 accepted; status={:#04x}",
            verified_status
        );

        Ok((accepted_features, queue_count))
    }
}

fn inspect_queues(
    common: u64,
    queue_count: u16,
    notify_multiplier: u32,
    notify_length: u64,
) -> Result<(u16, u16, u16, u16), &'static str> {
    if queue_count < 2 {
        return Err("VirtIO-GPU requires control and cursor queues");
    }

    if notify_multiplier == 0 {
        return Err("VirtIO notify multiplier is zero");
    }

    let mut sizes = [0u16; 2];
    let mut notify_offsets = [0u16; 2];

    for index in 0..2u16 {
        unsafe {
            // Select queue, then read its maximum size and notify offset.
            write_u16(common, 0x16, index);
            mmio_ordering();

            let size = read_u16(common, 0x18);
            let notify_offset = read_u16(common, 0x1e);

            if size < 2 || !size.is_power_of_two() {
                return Err("VirtIO reported an invalid queue size");
            }

            let notify_byte_offset = (notify_offset as u64)
                .checked_mul(notify_multiplier as u64)
                .ok_or("VirtIO notify offset overflow")?;

            let notify_end = notify_byte_offset
                .checked_add(2)
                .ok_or("VirtIO notify range overflow")?;

            if notify_end > notify_length || notify_byte_offset & 1 != 0 {
                return Err("VirtIO queue notification lies outside mapped region");
            }

            sizes[index as usize] = size;
            notify_offsets[index as usize] = notify_offset;

            kprintln!(
                "[VIRTIO-QUEUE] Queue {} maximum size={} notify_off={} notify_bytes={:#x}",
                index,
                size,
                notify_offset,
                notify_byte_offset
            );
        }
    }

    Ok((sizes[0], notify_offsets[0], sizes[1], notify_offsets[1]))
}

fn queue_layout_fits_one_page(size: u16) -> bool {
    let count = size as u64;
    let descriptor_bytes = count * 16;
    let available_bytes = 6 + count * 2;
    let used_bytes = 6 + count * 8;

    descriptor_bytes <= 4096 && available_bytes <= 4096 && used_bytes <= 4096
}

fn allocate_dma_page() -> Result<DmaPage, &'static str> {
    let physical_address = memory::allocate_frame().ok_or("Unable to allocate VirtIO DMA page")?;

    if physical_address == 0 || physical_address & 0xfff != 0 || physical_address >= (1u64 << 52) {
        let _ = memory::free_frame(physical_address);
        return Err("Invalid VirtIO DMA physical address");
    }

    let virtual_pointer = match hhdm::phys_to_virt(physical_address) {
        Some(pointer) => pointer,
        None => {
            let _ = memory::free_frame(physical_address);
            return Err("VirtIO DMA page is outside the HHDM");
        }
    };

    let virtual_address = virtual_pointer as u64;

    if virtual_address & 0xfff != 0 {
        let _ = memory::free_frame(physical_address);
        return Err("VirtIO DMA virtual address is not page-aligned");
    }

    unsafe {
        core::ptr::write_bytes(virtual_pointer, 0, 4096);
    }

    Ok(DmaPage {
        physical_address,
        virtual_address,
    })
}

fn free_queue_memory(queues: [QueueMemory; 2]) {
    for queue in queues {
        let _ = memory::free_frame(queue.descriptor.physical_address);
        let _ = memory::free_frame(queue.available.physical_address);
        let _ = memory::free_frame(queue.used.physical_address);
    }
}

fn allocate_queue_memory() -> Result<[QueueMemory; 2], &'static str> {
    let mut pages: [Option<DmaPage>; 6] = [None; 6];

    for index in 0..6 {
        match allocate_dma_page() {
            Ok(page) => pages[index] = Some(page),
            Err(error) => {
                for page in pages[..index].iter().flatten() {
                    let _ = memory::free_frame(page.physical_address);
                }
                return Err(error);
            }
        }
    }

    let page = |index: usize| pages[index].expect("Allocated VirtIO DMA page disappeared");

    Ok([
        QueueMemory {
            descriptor: page(0),
            available: page(1),
            used: page(2),
        },
        QueueMemory {
            descriptor: page(3),
            available: page(4),
            used: page(5),
        },
    ])
}

fn program_queue_addresses(
    common: u64,
    index: u16,
    expected_size: u16,
    expected_notify_offset: u16,
    memory: QueueMemory,
) -> Result<(), &'static str> {
    if !queue_layout_fits_one_page(expected_size) {
        return Err("VirtIO queue layout exceeds its allocated DMA pages");
    }

    unsafe {
        write_u16(common, 0x16, index);
        mmio_ordering();

        let maximum_size = read_u16(common, 0x18);
        let actual_notify_offset = read_u16(common, 0x1e);
        let enabled = read_u16(common, 0x1c);

        if maximum_size < expected_size {
            return Err("VirtIO queue maximum is smaller than the selected size");
        }

        if actual_notify_offset != expected_notify_offset {
            return Err("VirtIO queue notification offset changed unexpectedly");
        }

        if enabled != 0 {
            return Err("VirtIO queue was already enabled");
        }

        // Select the queue size explicitly; queue_size is a driver-writable
        // field bounded by the maximum reported by the device.
        write_u16(common, 0x18, expected_size);
        mmio_ordering();
        if read_u16(common, 0x18) != expected_size {
            return Err("VirtIO queue size selection readback failed");
        }

        // Modern VirtIO common configuration:
        // queue_desc   = 0x20
        // queue_driver = 0x28
        // queue_device = 0x30
        //
        // These are physical DMA addresses, not HHDM virtual addresses.
        write_u64(common, 0x20, memory.descriptor.physical_address);
        write_u64(common, 0x28, memory.available.physical_address);
        write_u64(common, 0x30, memory.used.physical_address);
        mmio_ordering();

        if read_u64(common, 0x20) != memory.descriptor.physical_address
            || read_u64(common, 0x28) != memory.available.physical_address
            || read_u64(common, 0x30) != memory.used.physical_address
        {
            return Err("VirtIO queue address register readback failed");
        }

        // Deliberately do not set queue_enable here.
        if read_u16(common, 0x1c) != 0 {
            return Err("VirtIO queue unexpectedly enabled during configuration");
        }
    }

    kprintln!(
        "[VIRTIO-DMA] Queue {} descriptor PA={:#018x} available PA={:#018x} used PA={:#018x}",
        index,
        memory.descriptor.physical_address,
        memory.available.physical_address,
        memory.used.physical_address
    );

    Ok(())
}

fn configure_queue_memory(
    common: u64,
    control_size: u16,
    control_notify: u16,
    cursor_size: u16,
    cursor_notify: u16,
) -> Result<[QueueMemory; 2], &'static str> {
    if !queue_layout_fits_one_page(control_size) || !queue_layout_fits_one_page(cursor_size) {
        return Err("VirtIO queue structures do not fit in one page each");
    }

    let queues = allocate_queue_memory()?;

    let first = program_queue_addresses(common, 0, control_size, control_notify, queues[0]);

    if let Err(error) = first {
        unsafe {
            write_u8(common, 0x14, 0);
            mmio_ordering();
        }
        free_queue_memory(queues);
        return Err(error);
    }

    let second = program_queue_addresses(common, 1, cursor_size, cursor_notify, queues[1]);

    if let Err(error) = second {
        unsafe {
            write_u8(common, 0x14, 0);
            mmio_ordering();
        }
        free_queue_memory(queues);
        return Err(error);
    }

    Ok(queues)
}

unsafe fn dma_write_u16(base: u64, offset: usize, value: u16) {
    core::ptr::write_volatile((base as *mut u8).add(offset).cast::<u16>(), value);
}

unsafe fn dma_write_u32(base: u64, offset: usize, value: u32) {
    core::ptr::write_volatile((base as *mut u8).add(offset).cast::<u32>(), value);
}

unsafe fn dma_write_u64(base: u64, offset: usize, value: u64) {
    core::ptr::write_volatile((base as *mut u8).add(offset).cast::<u64>(), value);
}

unsafe fn dma_read_u16(base: u64, offset: usize) -> u16 {
    core::ptr::read_volatile((base as *const u8).add(offset).cast::<u16>())
}

unsafe fn dma_read_u32(base: u64, offset: usize) -> u32 {
    core::ptr::read_volatile((base as *const u8).add(offset).cast::<u32>())
}

fn store_transport(transport: VirtioGpuTransport) {
    unsafe {
        core::ptr::write_volatile(core::ptr::addr_of_mut!(TRANSPORT), Some(transport));
    }
}

fn reset_device_only(common: u64) -> bool {
    unsafe {
        write_u8(common, 0x14, 0);
        mmio_ordering();
        for _ in 0..RESET_POLL_LIMIT {
            if read_u8(common, 0x14) == 0 {
                mmio_ordering();
                return true;
            }
            core::hint::spin_loop();
        }
    }
    false
}

fn zero_queue_memory(transport: &VirtioGpuTransport) {
    for queue in transport.queue_memory {
        unsafe {
            core::ptr::write_bytes(queue.descriptor.virtual_address as *mut u8, 0, 4096);
            core::ptr::write_bytes(queue.available.virtual_address as *mut u8, 0, 4096);
            core::ptr::write_bytes(queue.used.virtual_address as *mut u8, 0, 4096);
        }
    }
    unsafe {
        core::ptr::write_bytes(transport.request_dma.virtual_address as *mut u8, 0, 4096);
        core::ptr::write_bytes(transport.response_dma.virtual_address as *mut u8, 0, 4096);
    }
    mmio_ordering();
}

/// Reset the device, issue a bus-master clear request, and reconstruct queue 0.
/// R12 omits PCI Command readback; all DMA pages remain allocated across this operation.
fn reset_after_transaction_failure(transport: &mut VirtioGpuTransport) -> bool {
    transport.control_queue_ready = false;
    transport.control_busy = false;
    // A reset invalidates the driver's knowledge of any device-side resource.
    // Keep TheLevel backing pinned; never assume reset detached it safely.
    transport.gpu_resource_active = false;
    // A transport reset invalidates the device-side resource namespace. Keep
    // every associated backing pinned and make stale resources inaccessible.
    quarantine_all_gpu_resources();

    if !reset_device_only(transport.common_config) {
        transport.quarantined = true;
        kprintln!("[VIRTIO] CRITICAL: reset timed out; all DMA pages quarantined.");
        return false;
    }

    if let Err(error) = pci::disable_bus_mastering(transport.pci_device) {
        transport.quarantined = true;
        kprintln!(
            "[VIRTIO] CRITICAL: reset completed but bus mastering disable failed: {}",
            error
        );
        return false;
    }

    // Reset completion plus an issued bus-master clear request permits this
    // recovery path to continue. R12 deliberately omits PCI Command readback;
    // retained DMA pages remain allocated throughout recovery.
    transport.quarantined = false;
    zero_queue_memory(transport);
    transport.control_avail_index = 0;
    transport.control_used_index = 0;

    let (features, queues) = match negotiate_version_1(transport.common_config) {
        Ok(value) => value,
        Err(error) => {
            transport.quarantined = true;
            kprintln!(
                "[VIRTIO] Recovery failed during feature renegotiation: {}",
                error
            );
            return false;
        }
    };
    if features != transport.negotiated_features || queues < 2 {
        transport.quarantined = true;
        kprintln!("[VIRTIO] Recovery failed: negotiated device contract changed.");
        return false;
    }

    if let Err(error) = program_queue_addresses(
        transport.common_config,
        0,
        transport.control_queue_size,
        transport.control_notify_offset,
        transport.queue_memory[0],
    ) {
        transport.quarantined = true;
        kprintln!(
            "[VIRTIO] Recovery failed configuring control queue: {}",
            error
        );
        return false;
    }
    if let Err(error) = program_queue_addresses(
        transport.common_config,
        1,
        transport.cursor_queue_size,
        transport.cursor_notify_offset,
        transport.queue_memory[1],
    ) {
        transport.quarantined = true;
        kprintln!(
            "[VIRTIO] Recovery failed configuring cursor queue: {}",
            error
        );
        return false;
    }

    if let Err(error) = activate_control_queue(transport) {
        // The pages remain retained even if activation fails. If bus mastering
        // was re-enabled, make one final reset/disable attempt before returning.
        if reset_device_only(transport.common_config) {
            let _ = pci::disable_bus_mastering(transport.pci_device);
        }
        transport.quarantined = true;
        transport.control_queue_ready = false;
        kprintln!(
            "[VIRTIO] Recovery failed during queue activation: {}",
            error
        );
        return false;
    }

    transport.quarantined = false;
    transport.control_queue_ready = true;
    kprintln!("[VIRTIO] PASS: Device reset, bus-master clear request issued, and control-queue recovery completed.");
    true
}

fn activate_control_queue(transport: &mut VirtioGpuTransport) -> Result<(), &'static str> {
    if transport.quarantined {
        return Err("VirtIO transport is quarantined");
    }

    pci::enable_bus_mastering(transport.pci_device)?;
    unsafe {
        write_u16(transport.common_config, 0x16, 0);
        mmio_ordering();
        if read_u16(transport.common_config, 0x1c) != 0 {
            return Err("VirtIO control queue was unexpectedly enabled");
        }
        write_u16(transport.common_config, 0x1c, 1);
        mmio_ordering();
        if read_u16(transport.common_config, 0x1c) != 1 {
            return Err("VirtIO control queue enable readback failed");
        }

        let status = read_u8(transport.common_config, 0x14);
        if status & STATUS_FEATURES_OK == 0 {
            return Err("VirtIO FEATURES_OK was lost before DRIVER_OK");
        }
        write_u8(transport.common_config, 0x14, status | STATUS_DRIVER_OK);
        mmio_ordering();
        if read_u8(transport.common_config, 0x14) & STATUS_DRIVER_OK == 0 {
            return Err("VirtIO device rejected DRIVER_OK");
        }
    }
    transport.control_queue_ready = true;
    Ok(())
}

fn validate_completion_values(
    expected_id: u32,
    actual_id: u32,
    expected_length: u32,
    actual_length: u32,
    expected_response: u32,
    actual_response: u32,
) -> Result<(), &'static str> {
    if actual_id != expected_id {
        return Err("invalid used descriptor ID");
    }
    if actual_length != expected_length {
        return Err("invalid used response length");
    }
    if actual_response != expected_response {
        return Err("unexpected GPU response type");
    }
    Ok(())
}

fn test_completion_validation() -> Result<(), &'static str> {
    if validate_completion_values(0, 0, 24, 24, GPU_RESP_OK_NODATA, GPU_RESP_OK_NODATA).is_err() {
        return Err("valid completion rejected by validator");
    }
    if validate_completion_values(0, 1, 24, 24, GPU_RESP_OK_NODATA, GPU_RESP_OK_NODATA).is_ok() {
        return Err("malformed descriptor ID accepted");
    }
    if validate_completion_values(0, 0, 24, 23, GPU_RESP_OK_NODATA, GPU_RESP_OK_NODATA).is_ok() {
        return Err("malformed response length accepted");
    }
    if validate_completion_values(0, 0, 24, 24, GPU_RESP_OK_NODATA, GPU_RESP_ERR_UNSPEC).is_ok() {
        return Err("unexpected response type accepted");
    }
    kprintln!(
        "[VIRTIO-TEST] PASS: Malformed descriptor IDs, lengths, and response types rejected."
    );
    Ok(())
}

unsafe fn request_write_u32(request: u64, offset: usize, value: u32) {
    dma_write_u32(request, 24 + offset, value);
}

unsafe fn request_write_u64(request: u64, offset: usize, value: u64) {
    dma_write_u64(request, 24 + offset, value);
}

/// Encode the VirtIO-GPU transfer_to_host_2d body in protocol field order:
/// rect { x, y, width, height }, offset, resource_id, padding.
fn write_transfer_to_host_request(request: u64, resource_id: u32, width: u32, height: u32) {
    unsafe {
        request_write_u32(request, 0, 0); // rect.x
        request_write_u32(request, 4, 0); // rect.y
        request_write_u32(request, 8, width);
        request_write_u32(request, 12, height);
        request_write_u64(request, 16, 0); // backing offset
        request_write_u32(request, 24, resource_id);
        request_write_u32(request, 28, 0); // padding
    }
}

/// Encode the VirtIO-GPU resource_flush body: rect, resource_id, padding.
fn write_resource_flush_request(request: u64, resource_id: u32, width: u32, height: u32) {
    unsafe {
        request_write_u32(request, 0, 0); // rect.x
        request_write_u32(request, 4, 0); // rect.y
        request_write_u32(request, 8, width);
        request_write_u32(request, 12, height);
        request_write_u32(request, 16, resource_id);
        request_write_u32(request, 20, 0); // padding
    }
}

fn write_resource_id_request(request: u64, resource_id: u32) {
    unsafe {
        request_write_u32(request, 0, resource_id);
        request_write_u32(request, 4, 0); // protocol padding
    }
}

fn test_resource_lifecycle_layouts() -> Result<(), &'static str> {
    #[repr(align(8))]
    struct AlignedRequest([u8; 32]);

    let mut bytes = AlignedRequest([0u8; 32]);
    let request = bytes.0.as_mut_ptr() as u64;
    write_resource_id_request(request, 0x1234_5678);
    unsafe {
        if dma_read_u32(request, 24) != 0x1234_5678 || dma_read_u32(request, 28) != 0 {
            return Err("VirtIO-GPU detach/unref request layout test failed");
        }
    }
    kprintln!("[VIRTIO-TEST] PASS: RESOURCE_DETACH_BACKING and RESOURCE_UNREF layouts verified.");
    Ok(())
}

fn test_gpu_transfer_and_flush_layouts() -> Result<(), &'static str> {
    #[repr(align(8))]
    struct AlignedRequest([u8; 56]);

    let mut bytes = AlignedRequest([0u8; 56]);
    let request = bytes.0.as_mut_ptr() as u64;
    write_transfer_to_host_request(
        request,
        GPU_RESOURCE_ID,
        GPU_RESOURCE_WIDTH,
        GPU_RESOURCE_HEIGHT,
    );
    unsafe {
        if dma_read_u32(request, 24) != 0
            || dma_read_u32(request, 28) != 0
            || dma_read_u32(request, 32) != GPU_RESOURCE_WIDTH
            || dma_read_u32(request, 36) != GPU_RESOURCE_HEIGHT
            || dma_read_u32(request, 40) != 0
            || dma_read_u32(request, 44) != 0
            || dma_read_u32(request, 48) != GPU_RESOURCE_ID
            || dma_read_u32(request, 52) != 0
        {
            return Err("VirtIO-GPU transfer request layout test failed");
        }

        write_resource_flush_request(
            request,
            GPU_RESOURCE_ID,
            GPU_RESOURCE_WIDTH,
            GPU_RESOURCE_HEIGHT,
        );
        if dma_read_u32(request, 24) != 0
            || dma_read_u32(request, 28) != 0
            || dma_read_u32(request, 32) != GPU_RESOURCE_WIDTH
            || dma_read_u32(request, 36) != GPU_RESOURCE_HEIGHT
            || dma_read_u32(request, 40) != GPU_RESOURCE_ID
            || dma_read_u32(request, 44) != 0
        {
            return Err("VirtIO-GPU flush request layout test failed");
        }
    }
    kprintln!("[VIRTIO-TEST] PASS: TRANSFER_TO_HOST_2D and RESOURCE_FLUSH wire layouts verified.");
    Ok(())
}

/// Submit one synchronous control command. Descriptor IDs 0/1 are reused only
/// after the matching used-ring completion has been observed. This serial
/// submitter is safe for the current single-core, interrupts-disabled kernel.
fn submit_control_command(
    transport: &mut VirtioGpuTransport,
    command: u32,
    body_length: usize,
    response_length: usize,
    expected_response: u32,
    poll_limit: usize,
) -> Result<(), &'static str> {
    if transport.quarantined || !transport.control_queue_ready {
        return Err("VirtIO control queue is unavailable or quarantined");
    }
    if transport.control_busy {
        return Err("VirtIO control queue already has an in-flight request");
    }
    let request_length = 24usize
        .checked_add(body_length)
        .ok_or("VirtIO request length overflow")?;
    if request_length > 4096 || response_length < 24 || response_length > 4096 {
        return Err("VirtIO control request/response exceeds DMA page bounds");
    }

    let qsize = transport.control_queue_size as usize;
    let descriptor = transport.queue_memory[0].descriptor.virtual_address;
    let available = transport.queue_memory[0].available.virtual_address;
    let used = transport.queue_memory[0].used.virtual_address;
    let request = transport.request_dma.virtual_address;
    let response = transport.response_dma.virtual_address;
    let expected_used = transport.control_used_index;
    let expected_available = transport.control_avail_index;
    // Keep the next index in the function scope: it is committed to driver
    // state only after the device reports completion.
    let next_available = expected_available.wrapping_add(1);
    let notify_offset = (transport.control_notify_offset as u64)
        .checked_mul(transport.notify_multiplier as u64)
        .ok_or("VirtIO control notify offset overflow")?;
    if notify_offset.checked_add(2).ok_or("notify overflow")? > transport.notify_length
        || notify_offset & 1 != 0
    {
        return Err("VirtIO control notify address is out of range");
    }

    unsafe {
        if dma_read_u16(available, 2) != expected_available
            || dma_read_u16(used, 2) != expected_used
        {
            let _ = reset_after_transaction_failure(transport);
            store_transport(*transport);
            return Err("VirtIO ring indices do not match driver state (stale completion)");
        }

        // The caller has already populated the command body in this persistent
        // request page. Clear only the response page before giving it to device.
        core::ptr::write_bytes(response as *mut u8, 0, 4096);
        dma_write_u32(request, 0, command);
        dma_write_u32(request, 4, 0);
        dma_write_u64(request, 8, 0);
        dma_write_u32(request, 16, 0);
        dma_write_u32(request, 20, 0);

        // Descriptor 0 is the request; descriptor 1 is the device-writable response.
        dma_write_u64(descriptor, 0, transport.request_dma.physical_address);
        dma_write_u32(descriptor, 8, request_length as u32);
        dma_write_u16(descriptor, 12, DESC_F_NEXT);
        dma_write_u16(descriptor, 14, 1);
        dma_write_u64(descriptor, 16, transport.response_dma.physical_address);
        dma_write_u32(descriptor, 24, response_length as u32);
        dma_write_u16(descriptor, 28, DESC_F_WRITE);
        dma_write_u16(descriptor, 30, 0);

        let available_slot = (expected_available as usize) % qsize;
        dma_write_u16(available, 4 + available_slot * 2, 0);
        mmio_ordering();
        dma_write_u16(available, 2, next_available);
        mmio_ordering();
        transport.control_busy = true;

        fence(Ordering::Release);
        core::ptr::write_volatile((transport.notify_config + notify_offset) as *mut u16, 0);
        mmio_ordering();
    }

    let next_used = expected_used.wrapping_add(1);
    let mut completed = false;
    for _ in 0..poll_limit {
        let observed = unsafe { dma_read_u16(used, 2) };
        if observed == next_used {
            completed = true;
            break;
        }
        if observed != expected_used {
            let _ = reset_after_transaction_failure(transport);
            store_transport(*transport);
            return Err("VirtIO used index advanced unexpectedly");
        }
        core::hint::spin_loop();
    }

    if !completed {
        kprintln!("[VIRTIO] ERROR: control command {:#x} timed out.", command);
        if reset_after_transaction_failure(transport) {
            kprintln!(
                "[VIRTIO] PASS: Timeout recovery retained DMA pages and reinitialized queue 0."
            );
        } else {
            kprintln!("[VIRTIO] CRITICAL: Timeout recovery failed; DMA pages remain quarantined.");
        }
        store_transport(*transport);
        return Err("VirtIO control command timed out");
    }

    fence(Ordering::Acquire);
    let used_slot = (expected_used as usize) % qsize;
    let element = 4 + used_slot * 8;
    let used_id = unsafe { dma_read_u32(used, element) };
    let used_length = unsafe { dma_read_u32(used, element + 4) };
    let response_type = unsafe { dma_read_u32(response, 0) };
    transport.last_used_id = used_id;
    transport.last_used_length = used_length;
    transport.last_response_type = response_type;

    transport.control_avail_index = next_available;
    transport.control_used_index = next_used;
    transport.control_busy = false;

    if let Err(error) = validate_completion_values(
        0,
        used_id,
        response_length as u32,
        used_length,
        expected_response,
        response_type,
    ) {
        kprintln!(
            "[VIRTIO] ERROR: control completion rejected: {} (id={}, len={}, response={:#x})",
            error,
            used_id,
            used_length,
            response_type
        );
        if reset_after_transaction_failure(transport) {
            kprintln!(
                "[VIRTIO] PASS: Invalid completion rejected; device reset and queue recovered."
            );
        } else {
            kprintln!("[VIRTIO] CRITICAL: Invalid completion left DMA pages quarantined.");
        }
        store_transport(*transport);
        return Err(error);
    }

    kprintln!("[VIRTIO] Control completion: avail_idx={} used_idx={} descriptor={} length={} response={:#x}",
        transport.control_avail_index, transport.control_used_index,
        used_id, used_length, response_type);
    store_transport(*transport);
    Ok(())
}

fn submit_get_display_info(
    transport: &mut VirtioGpuTransport,
    poll_limit: usize,
) -> Result<(), &'static str> {
    submit_control_command(
        transport,
        GPU_CMD_GET_DISPLAY_INFO,
        0,
        GPU_DISPLAY_INFO_RESPONSE_BYTES,
        GPU_RESP_OK_DISPLAY_INFO,
        poll_limit,
    )?;

    let response = transport.response_dma.virtual_address;
    let mut enabled_scanouts = 0u32;
    let mut primary_width = 0u32;
    let mut primary_height = 0u32;
    for index in 0..16usize {
        let base = 24 + index * 24;
        let x = unsafe { dma_read_u32(response, base) };
        let y = unsafe { dma_read_u32(response, base + 4) };
        let width = unsafe { dma_read_u32(response, base + 8) };
        let height = unsafe { dma_read_u32(response, base + 12) };
        let enabled = unsafe { dma_read_u32(response, base + 16) };
        let flags = unsafe { dma_read_u32(response, base + 20) };
        let _ = flags;

        if enabled > 1
            || (enabled == 1
                && (width == 0
                    || height == 0
                    || x.checked_add(width).is_none()
                    || y.checked_add(height).is_none()))
        {
            let _ = reset_after_transaction_failure(transport);
            store_transport(*transport);
            return Err("VirtIO GPU returned malformed scanout information");
        }
        if enabled == 1 {
            if enabled_scanouts == 0 {
                primary_width = width;
                primary_height = height;
            }
            enabled_scanouts += 1;
            kprintln!(
                "[VIRTIO] Scanout {}: {}x{} at ({}, {})",
                index,
                width,
                height,
                x,
                y
            );
        }
    }
    if enabled_scanouts == 0 {
        return Err("VirtIO GPU reported no enabled scanout");
    }
    kprintln!(
        "[VIRTIO] GET_DISPLAY_INFO complete: {} enabled scanout(s), primary={}x{}",
        enabled_scanouts,
        primary_width,
        primary_height
    );
    Ok(())
}

fn test_timeout_recovery(transport: &mut VirtioGpuTransport) -> Result<(), &'static str> {
    // Deliberately use a zero-iteration completion deadline after publishing
    // a valid command. This exercises the real timeout -> reset -> queue rebuild
    // path without relying on an unreliable device-side hang.
    let result = submit_get_display_info(transport, 0);
    if result != Err("VirtIO control command timed out") {
        return Err("forced zero-deadline request did not take the timeout path");
    }
    if transport.quarantined
        || !transport.control_queue_ready
        || transport.control_avail_index != 0
        || transport.control_used_index != 0
    {
        return Err("VirtIO timeout recovery did not restore a clean queue");
    }
    kprintln!("[VIRTIO-TEST] PASS: Forced timeout reset and queue reinitialization verified.");
    Ok(())
}

fn test_unexpected_response_recovery(
    transport: &mut VirtioGpuTransport,
) -> Result<(), &'static str> {
    // VirtIO-GPU must reject an unknown command with an error response.
    // The common completion validator expects OK_NODATA and must reset/recover.
    let result = submit_control_command(
        transport,
        0xffff_fffe,
        0,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    );
    if result != Err("unexpected GPU response type")
        || transport.quarantined
        || !transport.control_queue_ready
        || transport.control_avail_index != 0
        || transport.control_used_index != 0
        || transport.last_used_id != 0
        || transport.last_used_length != GPU_NODATA_RESPONSE_BYTES as u32
        || transport.last_response_type != GPU_RESP_ERR_UNSPEC
    {
        return Err("unknown command did not produce the expected ERR_UNSPEC response/recovery");
    }
    kprintln!(
        "[VIRTIO-TEST] PASS: Unexpected device response rejected and reset recovery verified."
    );
    Ok(())
}

fn aera_title_glyph_row(character: u8, row: u32) -> u8 {
    const A: [u8; 7] = [
        0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
    ];
    const E: [u8; 7] = [
        0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111,
    ];
    const R: [u8; 7] = [
        0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001,
    ];
    if row >= 7 {
        return 0;
    }
    match character {
        b'A' => A[row as usize],
        b'E' => E[row as usize],
        b'R' => R[row as usize],
        _ => 0,
    }
}

fn d29_display_test_pixel(x: u32, y: u32) -> u32 {
    // Strong, deliberately unmistakable test image: dark title band, a large
    // white AERA wordmark, eight saturated colour blocks, and a white frame.
    if y < 60 {
        let mut color = 0xff10_1830;
        let title_x = x.saturating_sub(18);
        let glyph_index = title_x / 36;
        let within_glyph_x = (title_x % 36) / 6;
        let glyph_row = y.saturating_sub(12) / 5;
        if glyph_index < 4 && within_glyph_x < 5 && glyph_row < 7 {
            let character = [b'A', b'E', b'R', b'A'][glyph_index as usize];
            let bits = aera_title_glyph_row(character, glyph_row);
            if (bits & (1 << (4 - within_glyph_x))) != 0 {
                color = 0xffff_ffff;
            }
        }
        if y >= 48 && y < 54 {
            color = 0xff20_c0_ff;
        }
        return color;
    }

    let column = (x / 80).min(3);
    let lower = y >= 150;
    let colors = if lower {
        [0xffff_00ff, 0xffff_8000, 0xff00_ffff, 0xffff_ffff]
    } else {
        [0xffff_2020, 0xff20_ff20, 0xff20_40ff, 0xffff_e020]
    };
    let mut color = colors[column as usize];
    if x == 0 || x == GPU_RESOURCE_WIDTH - 1 || y == 60 || y == GPU_RESOURCE_HEIGHT - 1 {
        color = 0xffff_ffff;
    }
    color
}

fn fill_test_pattern(handle: u64, owner: u64) -> Result<usize, &'static str> {
    let page_count = crate::thelevel_resources::pin_for_device(handle, owner)?;
    let mut page_pointers = [core::ptr::null_mut::<u8>(); 256];
    for index in 0..page_count {
        let physical = crate::thelevel_resources::pinned_page(handle, owner, index)?;
        if physical == 0 || physical & 0xfff != 0 || physical >= (1u64 << 52) {
            return Err("TheLevel backing page has an invalid DMA physical address");
        }
        page_pointers[index] =
            hhdm::phys_to_virt(physical).ok_or("TheLevel GPU backing page is outside HHDM")?;
    }

    for y in 0..GPU_RESOURCE_HEIGHT {
        for x in 0..GPU_RESOURCE_WIDTH {
            let pixel = d29_display_test_pixel(x, y);
            let byte_offset = (y as u64 * GPU_RESOURCE_PITCH as u64) + x as u64 * 4;
            let page_index = (byte_offset / 4096) as usize;
            let in_page = (byte_offset % 4096) as usize;
            unsafe {
                core::ptr::write_volatile(
                    page_pointers[page_index].add(in_page).cast::<u32>(),
                    pixel,
                );
            }
        }
    }
    Ok(page_count)
}

fn test_gpu_surface_layout_bounds() -> Result<(), &'static str> {
    let (pitch, bytes, pages) = checked_gpu_surface_layout(320, 240)?;
    if (pitch, bytes, pages) != (1280, 307_200, 75) {
        return Err("GPU surface baseline layout calculation failed");
    }
    let (_, max_bytes, max_pages) = checked_gpu_surface_layout(512, 508)?;
    if max_bytes != 1_040_384 || max_pages != 254 {
        return Err("GPU surface attach-request upper boundary calculation failed");
    }
    if checked_gpu_surface_layout(512, 509).is_ok() {
        return Err("GPU surface accepted a 255-page attach request");
    }
    let (wide_pitch, wide_bytes, wide_pages) = checked_gpu_surface_layout(640, 400)?;
    if (wide_pitch, wide_bytes, wide_pages) != (2560, 1_024_000, 250) {
        return Err("640x400 primary surface layout is not the expected 250-page allocation");
    }
    if checked_gpu_surface_layout(640, 480).is_ok() {
        return Err(
            "GPU surface accepted a 640x480 backing beyond the current 256-page TheLevel cap",
        );
    }
    if checked_gpu_surface_layout(0, 240).is_ok()
        || checked_gpu_surface_layout(320, 0).is_ok()
        || checked_gpu_surface_layout(u32::MAX, 2).is_ok()
    {
        return Err("GPU surface accepted invalid or overflowing dimensions");
    }
    kprintln!("[GPU-RESOURCES] PASS: Surface pitch, byte length, page rounding and 254-page DMA request boundary verified.");
    Ok(())
}

fn test_gpu_resource_registry() -> Result<(), &'static str> {
    test_gpu_surface_layout_bounds()?;
    let handle = reserve_gpu_resource(
        u64::MAX - 0xD201,
        0x7fff_fffe,
        127,
        63,
        0x1234,
        GPU_RESOURCE_STATE_READY,
    )?;
    let (width, height, pitch) = graphics_resource_info(handle, u64::MAX - 0xD201)?;
    if (width, height, pitch) != (127, 63, 508) {
        return Err("GPU resource registry dimensions/pitch test failed");
    }
    if graphics_resource_info(handle, u64::MAX - 0xD202).is_ok() {
        return Err("GPU resource registry accepted a foreign owner");
    }
    let (slot, mut entry) = lookup_gpu_resource(handle, u64::MAX - 0xD201)?;
    entry.state = GPU_RESOURCE_STATE_FREE;
    entry.owner_pid = 0;
    entry.backing_handle = 0;
    set_gpu_entry(slot, entry);
    if graphics_resource_info(handle, u64::MAX - 0xD201).is_ok() {
        return Err("GPU resource registry accepted a stale handle");
    }
    kprintln!("[GPU-RESOURCES] PASS: Generation handles, owner isolation, dimensions and stale-handle rejection verified.");
    Ok(())
}

fn create_and_present_test_resource(
    transport: &mut VirtioGpuTransport,
) -> Result<(), &'static str> {
    if transport.gpu_resource_active {
        return Err("AERA GPU test resource already exists");
    }
    test_gpu_transfer_and_flush_layouts()?;
    let handle = crate::thelevel_resources::allocate(GPU_RESOURCE_OWNER, GPU_RESOURCE_BYTES)?;
    let page_count = match fill_test_pattern(handle, GPU_RESOURCE_OWNER) {
        Ok(count) => count,
        Err(error) => {
            let _ = crate::thelevel_resources::unpin_from_device(handle, GPU_RESOURCE_OWNER);
            let _ = crate::thelevel_resources::free(handle, GPU_RESOURCE_OWNER);
            return Err(error);
        }
    };
    if page_count == 0 || 8 + page_count * 16 + 24 > 4096 {
        // The backing remains pinned until it is proven detached; this check
        // happens before any GPU command, so release is safe here.
        let _ = crate::thelevel_resources::unpin_from_device(handle, GPU_RESOURCE_OWNER);
        let _ = crate::thelevel_resources::free(handle, GPU_RESOURCE_OWNER);
        return Err("TheLevel backing list exceeds one request DMA page");
    }

    transport.gpu_resource_handle = handle;
    transport.gpu_resource_id = GPU_RESOURCE_ID;

    unsafe {
        request_write_u32(transport.request_dma.virtual_address, 0, GPU_RESOURCE_ID);
        request_write_u32(transport.request_dma.virtual_address, 4, 1); // B8G8R8A8_UNORM
        request_write_u32(transport.request_dma.virtual_address, 8, GPU_RESOURCE_WIDTH);
        request_write_u32(
            transport.request_dma.virtual_address,
            12,
            GPU_RESOURCE_HEIGHT,
        );
    }
    submit_control_command(
        transport,
        GPU_CMD_RESOURCE_CREATE_2D,
        16,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    kprintln!("[VIRTIO] PASS: 640x400 2D resource created.");

    unsafe {
        request_write_u32(transport.request_dma.virtual_address, 0, GPU_RESOURCE_ID);
        request_write_u32(transport.request_dma.virtual_address, 4, page_count as u32);
        for index in 0..page_count {
            let physical =
                crate::thelevel_resources::pinned_page(handle, GPU_RESOURCE_OWNER, index)?;
            let base = 8 + index * 16;
            request_write_u64(transport.request_dma.virtual_address, base, physical);
            request_write_u32(transport.request_dma.virtual_address, base + 8, 4096);
            request_write_u32(transport.request_dma.virtual_address, base + 12, 0);
        }
    }
    let attach_length = 8 + page_count * 16;
    submit_control_command(
        transport,
        GPU_CMD_RESOURCE_ATTACH_BACKING,
        attach_length,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    kprintln!(
        "[VIRTIO] PASS: {} TheLevel backing pages attached to GPU resource.",
        page_count
    );
    kprintln!(
        "[GPU-RESOURCES] Primary surface: {}x{}, pitch={} bytes, backing={} bytes, pages={}",
        GPU_RESOURCE_WIDTH,
        GPU_RESOURCE_HEIGHT,
        GPU_RESOURCE_PITCH,
        GPU_RESOURCE_BYTES,
        page_count
    );

    unsafe {
        request_write_u32(transport.request_dma.virtual_address, 0, 0); // rect.x
        request_write_u32(transport.request_dma.virtual_address, 4, 0); // rect.y
        request_write_u32(transport.request_dma.virtual_address, 8, GPU_RESOURCE_WIDTH);
        request_write_u32(
            transport.request_dma.virtual_address,
            12,
            GPU_RESOURCE_HEIGHT,
        );
        request_write_u32(transport.request_dma.virtual_address, 16, 0); // scanout_id
        request_write_u32(transport.request_dma.virtual_address, 20, GPU_RESOURCE_ID);
    }
    submit_control_command(
        transport,
        GPU_CMD_SET_SCANOUT,
        24,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    kprintln!("[VIRTIO] PASS: GPU resource bound to scanout 0.");

    write_transfer_to_host_request(
        transport.request_dma.virtual_address,
        GPU_RESOURCE_ID,
        GPU_RESOURCE_WIDTH,
        GPU_RESOURCE_HEIGHT,
    );
    submit_control_command(
        transport,
        GPU_CMD_TRANSFER_TO_HOST_2D,
        32,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;
    kprintln!("[VIRTIO] PASS: TheLevel pixel backing transferred to host resource.");

    write_resource_flush_request(
        transport.request_dma.virtual_address,
        GPU_RESOURCE_ID,
        GPU_RESOURCE_WIDTH,
        GPU_RESOURCE_HEIGHT,
    );
    submit_control_command(
        transport,
        GPU_CMD_RESOURCE_FLUSH,
        24,
        GPU_NODATA_RESPONSE_BYTES,
        GPU_RESP_OK_NODATA,
        COMPLETION_POLL_LIMIT,
    )?;

    let registry_handle = register_primary_gpu_resource(handle)?;
    let (primary_slot, mut primary_entry) =
        lookup_gpu_resource(registry_handle, GPU_RESOURCE_OWNER)?;
    primary_entry.scanout_id = 0;
    set_gpu_entry(primary_slot, primary_entry);
    let (registered_width, registered_height, registered_pitch) =
        graphics_resource_info(registry_handle, GPU_RESOURCE_OWNER)?;
    if registered_width != GPU_RESOURCE_WIDTH
        || registered_height != GPU_RESOURCE_HEIGHT
        || registered_pitch != GPU_RESOURCE_PITCH
    {
        return Err("Primary GPU resource registry metadata mismatch");
    }
    transport.gpu_resource_active = true;
    kprintln!(
        "[GPU-RESOURCES] PASS: Primary scanout registered with generation-safe kernel handle."
    );
    kprintln!(
        "[DISPLAY-TEST] PASS: 640x400 AERA title, white frame, and eight high-contrast colour blocks submitted to scanout 0."
    );
    kprintln!(
        "[THELEVEL] PASS: GPU backing remains pinned; free/reap cannot reclaim attached pages."
    );
    store_transport(*transport);
    test_copperlist_hardware_present(handle)?;
    // CopperList's backend submits through its own copied transport state.
    // Pull the advanced ring indices back before the caller stores this copy,
    // otherwise the subsequent resource-lifecycle test would see stale indices.
    *transport =
        transport_state().ok_or("VirtIO transport disappeared after CopperList Present")?;
    Ok(())
}

/// Exercise a second process-owned resource through create, direct presentation,
/// scanout handoff, detach and destruction. The backing is only unpinned after
/// DETACH_BACKING and RESOURCE_UNREF have both completed successfully.
fn test_secondary_resource_lifecycle(
    transport: &mut VirtioGpuTransport,
) -> Result<(), &'static str> {
    if !transport.gpu_resource_active || transport.gpu_resource_id != GPU_RESOURCE_ID {
        return Err("Primary GPU resource must remain active during lifecycle test");
    }
    test_resource_lifecycle_layouts()?;
    // Use the same public kernel resource service intended for future graphics
    // clients, rather than a one-off hard-coded resource-ID test.
    let test_owner = u64::MAX - 0xD220;
    crate::capability::grant(test_owner, abi::CapRights::GRAPHICS_SUBMIT)?;
    let (surface, backing) = create_surface(test_owner, 64, 64)?;
    let (width, height, pitch) = graphics_resource_info(surface, test_owner)?;
    if graphics_resource_info(surface, test_owner + 1).is_ok() {
        return Err("GPU surface registry accepted a foreign process owner");
    }
    if (width, height, pitch) != (64, 64, 256) {
        return Err("Managed secondary GPU surface metadata mismatch");
    }
    if crate::thelevel_resources::free(backing, test_owner).is_ok() {
        return Err("TheLevel freed GPU backing while attached");
    }
    let buffer = crate::copperlist::BufferHandle::new(backing)
        .ok_or("GPU surface returned an invalid TheLevel backing handle")?;
    let mut surface_list = crate::copperlist::CopperList::new();
    surface_list
        .fill(buffer, 0, 64 * 64 * 4, 0xff20_8040)
        .map_err(|_| "CopperList rejected managed surface fill")?;
    surface_list
        .present_surface(buffer)
        .map_err(|_| "CopperList rejected managed surface presentation")?;
    submit_process_copper_list(test_owner, &surface_list)?;
    let primary_handle =
        unsafe { core::ptr::read_volatile(core::ptr::addr_of!(PRIMARY_GPU_REGISTRY_HANDLE)) };
    if primary_handle == 0 {
        return Err("Primary GPU registry handle was not retained");
    }
    // Destroy the still-presented user surface directly. The teardown path
    // must restore the persistent primary scanout before freeing its backing.
    destroy_surface(surface, test_owner)?;
    let (_, primary_entry) = lookup_gpu_resource(primary_handle, GPU_RESOURCE_OWNER)?;
    if primary_entry.scanout_id != 0 {
        return Err("Destroying a process surface did not restore primary scanout zero");
    }
    if graphics_resource_info(surface, test_owner).is_ok()
        || crate::thelevel_resources::buffer_len(backing, test_owner).is_ok()
    {
        return Err("Destroyed GPU surface or backing remained accessible");
    }
    // Exercise the exact process-exit cleanup hook as well as explicit destroy.
    let (exit_surface, exit_backing) = create_surface(test_owner, 32, 32)?;
    let _ = exit_surface;
    crate::virtio_gpu::release_owner_surfaces(test_owner)?;
    if crate::thelevel_resources::buffer_len(exit_backing, test_owner).is_ok() {
        return Err("Process GPU-surface cleanup retained its TheLevel backing");
    }
    let _ = crate::capability::revoke_owner(test_owner);
    if !transport.gpu_resource_active || transport.gpu_resource_id != GPU_RESOURCE_ID {
        return Err("Secondary resource lifecycle disturbed the primary scanout");
    }
    *transport =
        transport_state().ok_or("VirtIO transport disappeared after managed resource lifecycle")?;
    kprintln!("[GPU-RESOURCES] PASS: Dynamic surface creation, backing pin, detach/unref, owner checks and reclamation verified.");
    Ok(())
}

/// CopperList backend for the single active scanout.
///
/// User buffers remain process-owned CPU resources. Fill and Copy execute in
/// the kernel through TheLevel's checked page-aware helpers. Present stages the
/// process buffer into the pinned scanout backing and performs a synchronous
/// VirtIO transfer/flush. User code never receives a physical address or queue
/// pointer.
pub struct VirtioGpuCopperBackend {
    owner_pid: u64,
    completed_fence: u64,
}

impl VirtioGpuCopperBackend {
    pub const fn new() -> Self {
        Self {
            owner_pid: GPU_RESOURCE_OWNER,
            completed_fence: 0,
        }
    }

    pub const fn for_process(owner_pid: u64) -> Self {
        Self {
            owner_pid,
            completed_fence: 0,
        }
    }
}

impl crate::copperlist::Backend for VirtioGpuCopperBackend {
    type Error = &'static str;
    type Fence = u64;

    fn submit_batch(
        &mut self,
        commands: &[crate::copperlist::Command],
    ) -> Result<Self::Fence, Self::Error> {
        if commands.is_empty() {
            return Err("CopperList batch is empty");
        }
        let mut transport = transport_state().ok_or("VirtIO transport is unavailable")?;
        if !transport.gpu_resource_active || transport.quarantined {
            return Err("VirtIO GPU resource is not ready for presentation");
        }

        // Preflight every command and every handle/range before executing any
        // part of the batch. All user resources must belong to owner_pid. Bound
        // total CPU-side memory work because the current scheduler is cooperative.
        let mut batch_bytes = 0u64;
        for command in commands {
            match *command {
                crate::copperlist::Command::Nop => {}
                crate::copperlist::Command::Fill {
                    destination,
                    offset,
                    length,
                    ..
                } => {
                    batch_bytes = batch_bytes
                        .checked_add(length)
                        .ok_or("CopperList batch byte count overflow")?;
                    if batch_bytes > MAX_COPPER_BATCH_BYTES {
                        return Err("CopperList batch exceeds the bounded CPU-work budget");
                    }
                    crate::thelevel_resources::validate_range(
                        destination.raw(),
                        self.owner_pid,
                        offset,
                        length,
                        true,
                    )?;
                    if offset & 3 != 0 || length & 3 != 0 {
                        return Err("CopperList Fill requires u32-aligned ranges");
                    }
                }
                crate::copperlist::Command::Copy {
                    source,
                    destination,
                    source_offset,
                    destination_offset,
                    length,
                } => {
                    let copy_cost = length
                        .checked_mul(2)
                        .ok_or("CopperList copy work estimate overflow")?;
                    batch_bytes = batch_bytes
                        .checked_add(copy_cost)
                        .ok_or("CopperList batch byte count overflow")?;
                    if batch_bytes > MAX_COPPER_BATCH_BYTES {
                        return Err("CopperList batch exceeds the bounded CPU-work budget");
                    }
                    crate::thelevel_resources::validate_range(
                        source.raw(),
                        self.owner_pid,
                        source_offset,
                        length,
                        false,
                    )?;
                    crate::thelevel_resources::validate_range(
                        destination.raw(),
                        self.owner_pid,
                        destination_offset,
                        length,
                        true,
                    )?;
                }
                crate::copperlist::Command::PresentSurface { backing } => {
                    let surface = lookup_gpu_surface_by_backing(backing.raw(), self.owner_pid)?;
                    let (_, entry) = lookup_gpu_resource(surface, self.owner_pid)?;
                    let surface_bytes = (entry.pitch as u64)
                        .checked_mul(entry.height as u64)
                        .ok_or("GPU surface presentation size overflow")?;
                    batch_bytes = batch_bytes
                        .checked_add(surface_bytes)
                        .ok_or("CopperList batch byte count overflow")?;
                    if batch_bytes > MAX_COPPER_BATCH_BYTES {
                        return Err("CopperList batch exceeds the bounded presentation budget");
                    }
                }
                crate::copperlist::Command::Present {
                    source,
                    width,
                    height,
                    pitch,
                } => {
                    if width != GPU_RESOURCE_WIDTH
                        || height != GPU_RESOURCE_HEIGHT
                        || pitch != GPU_RESOURCE_PITCH
                    {
                        return Err(
                            "CopperList Present dimensions/pitch do not match active scanout",
                        );
                    }
                    let required = (pitch as u64)
                        .checked_mul(height as u64)
                        .ok_or("CopperList Present size overflow")?;
                    let present_cost = required
                        .checked_mul(2)
                        .ok_or("CopperList Present work estimate overflow")?;
                    batch_bytes = batch_bytes
                        .checked_add(present_cost)
                        .ok_or("CopperList batch byte count overflow")?;
                    if batch_bytes > MAX_COPPER_BATCH_BYTES {
                        return Err("CopperList batch exceeds the bounded CPU-work budget");
                    }
                    crate::thelevel_resources::validate_range(
                        source.raw(),
                        self.owner_pid,
                        0,
                        required,
                        false,
                    )?;
                    if crate::thelevel_resources::buffer_len(source.raw(), self.owner_pid)?
                        < required
                    {
                        return Err("CopperList Present source buffer is too small");
                    }
                }
            }
        }

        // Execute only after complete-batch validation. The active scanout
        // backing is a persistent kernel-owned TheLevel resource and remains
        // pinned for as long as the GPU has it attached.
        for command in commands {
            match *command {
                crate::copperlist::Command::Nop => {}
                crate::copperlist::Command::Fill {
                    destination,
                    offset,
                    length,
                    value,
                } => {
                    crate::thelevel_resources::fill_range(
                        destination.raw(),
                        self.owner_pid,
                        offset,
                        length,
                        value,
                    )?;
                }
                crate::copperlist::Command::Copy {
                    source,
                    destination,
                    source_offset,
                    destination_offset,
                    length,
                } => {
                    crate::thelevel_resources::copy_range(
                        source.raw(),
                        self.owner_pid,
                        source_offset,
                        destination.raw(),
                        self.owner_pid,
                        destination_offset,
                        length,
                    )?;
                }
                crate::copperlist::Command::PresentSurface { backing } => {
                    present_surface_by_backing(backing.raw(), self.owner_pid)?;
                    transport = transport_state()
                        .ok_or("VirtIO transport disappeared after surface Present")?;
                }
                crate::copperlist::Command::Present {
                    source,
                    height,
                    pitch,
                    ..
                } => {
                    let required = (pitch as u64)
                        .checked_mul(height as u64)
                        .ok_or("CopperList Present size overflow")?;
                    crate::thelevel_resources::copy_range(
                        source.raw(),
                        self.owner_pid,
                        0,
                        transport.gpu_resource_handle,
                        GPU_RESOURCE_OWNER,
                        0,
                        required,
                    )?;
                    let primary_handle = unsafe {
                        core::ptr::read_volatile(core::ptr::addr_of!(PRIMARY_GPU_REGISTRY_HANDLE))
                    };
                    if primary_handle == 0 {
                        return Err("Primary GPU surface is not registered");
                    }
                    // Rebind the primary scanout before transfer/flush. This
                    // also restores the primary after a process surface used it.
                    present_surface(primary_handle, GPU_RESOURCE_OWNER)?;
                    transport = transport_state()
                        .ok_or("VirtIO transport disappeared after primary Present")?;
                }
            }
        }

        let fence = allocate_copper_fence()?;
        self.completed_fence = fence;
        store_transport(transport);
        Ok(fence)
    }

    fn wait(&mut self, fence: Self::Fence) -> Result<(), Self::Error> {
        if fence == 0 || fence != self.completed_fence {
            return Err("CopperList fence is stale or incomplete");
        }
        Ok(())
    }
}

/// Submit a kernel-built CopperList for a specific process owner. Completion
/// is synchronous on the current single-core queue, so the returned fence has
/// already passed its wait operation.
pub fn submit_process_copper_list(
    owner_pid: u64,
    list: &crate::copperlist::CopperList,
) -> Result<u64, &'static str> {
    if owner_pid == 0 || owner_pid == GPU_RESOURCE_OWNER {
        return Err("Invalid user CopperList owner");
    }
    let mut backend = VirtioGpuCopperBackend::for_process(owner_pid);
    let fence = match list.submit(&mut backend) {
        Ok(fence) => fence,
        Err(crate::copperlist::SubmitError::Empty) => {
            return Err("CopperList batch is empty");
        }
        Err(crate::copperlist::SubmitError::Backend(reason)) => return Err(reason),
    };
    crate::copperlist::CopperList::wait(&mut backend, fence)?;
    Ok(fence)
}

fn test_copperlist_hardware_present(handle: u64) -> Result<(), &'static str> {
    let buffer = crate::copperlist::BufferHandle::new(handle)
        .ok_or("Invalid TheLevel handle for CopperList test")?;
    let mut list = crate::copperlist::CopperList::new();
    list.present(
        buffer,
        GPU_RESOURCE_WIDTH,
        GPU_RESOURCE_HEIGHT,
        GPU_RESOURCE_PITCH,
    )
    .map_err(|_| "CopperList rejected the GPU test presentation")?;

    let mut backend = VirtioGpuCopperBackend::new();
    let fence = list
        .submit(&mut backend)
        .map_err(|_| "CopperList hardware submission failed")?;
    crate::copperlist::CopperList::wait(&mut backend, fence)
        .map_err(|_| "CopperList hardware fence wait failed")?;
    kprintln!(
        "[COPPERLIST] PASS: Present command reached VirtIO-GPU and completed transfer/flush."
    );
    Ok(())
}

pub fn map_and_probe(gpu: pci::PciDevice, caps: VirtioGpuCapabilities) -> Result<(), &'static str> {
    let common = caps.common.ok_or("Missing common configuration region")?;
    let notify = caps.notify.ok_or("Missing notify configuration region")?;
    let isr = caps.isr.ok_or("Missing ISR region")?;

    // Do not inherit bus-master permission from firmware or an earlier driver.
    // R12 issues the clear request but intentionally omits post-write readback.
    // R16 separates the call boundary, callee body, return-value construction,
    // and caller continuation using only the independent debug console.
    unsafe {
        crate::serial::debugcon_byte(b'Q');
    }
    let clear_result = pci::disable_bus_mastering(gpu);
    unsafe {
        crate::serial::debugcon_byte(b'C');
    }
    clear_result?;
    // Avoid COM1 formatting at this early PCI/MMIO boundary; debugcon marker c records continuation.
    unsafe {
        crate::serial::debugcon_byte(b'c');
    }

    if common.length < COMMON_CONFIG_MINIMUM {
        return Err("VirtIO common configuration region is too short");
    }
    unsafe {
        crate::serial::debugcon_byte(b'L');
    }

    let mut mapped: [Option<MappedRegion>; 4] = [None; 4];

    unsafe {
        crate::serial::debugcon_byte(b'M');
    }
    let common_result = map_region(common, 0);
    unsafe {
        crate::serial::debugcon_byte(b'm');
    }
    mapped[0] = Some(common_result?);

    unsafe {
        crate::serial::debugcon_byte(b'N');
    }
    let notify_result = map_region(notify, 1);
    unsafe {
        crate::serial::debugcon_byte(b'n');
    }
    mapped[1] = match notify_result {
        Ok(region) => Some(region),
        Err(error) => {
            rollback(&mapped);
            return Err(error);
        }
    };

    unsafe {
        crate::serial::debugcon_byte(b'I');
    }
    let isr_result = map_region(isr, 2);
    unsafe {
        crate::serial::debugcon_byte(b'i');
    }
    mapped[2] = match isr_result {
        Ok(region) => Some(region),
        Err(error) => {
            rollback(&mapped);
            return Err(error);
        }
    };

    if let Some(device) = caps.device {
        unsafe {
            crate::serial::debugcon_byte(b'D');
        }
        let device_result = map_region(device, 3);
        unsafe {
            crate::serial::debugcon_byte(b'd');
        }
        mapped[3] = match device_result {
            Ok(region) => Some(region),
            Err(error) => {
                rollback(&mapped);
                return Err(error);
            }
        };
    }

    let common_address = mapped[0]
        .ok_or("Common configuration mapping disappeared")?
        .access_address;

    let (negotiated_features, queue_count) = match negotiate_version_1(common_address) {
        Ok(result) => result,
        Err(error) => {
            rollback(&mapped);
            return Err(error);
        }
    };

    let notify_region = mapped[1].ok_or("Notify mapping disappeared")?;
    let _isr_region = mapped[2].ok_or("ISR mapping disappeared")?;

    let (control_queue_size, control_notify_offset, cursor_queue_size, cursor_notify_offset) =
        match inspect_queues(
            common_address,
            queue_count,
            notify.notify_multiplier,
            notify_region.length,
        ) {
            Ok(values) => values,
            Err(error) => {
                rollback(&mapped);
                return Err(error);
            }
        };

    let queue_memory = match configure_queue_memory(
        common_address,
        control_queue_size,
        control_notify_offset,
        cursor_queue_size,
        cursor_notify_offset,
    ) {
        Ok(queues) => queues,
        Err(error) => {
            rollback(&mapped);
            return Err(error);
        }
    };

    let request_dma = match allocate_dma_page() {
        Ok(page) => page,
        Err(error) => {
            free_queue_memory(queue_memory);
            rollback(&mapped);
            return Err(error);
        }
    };
    let response_dma = match allocate_dma_page() {
        Ok(page) => page,
        Err(error) => {
            // No device DMA has been enabled; queue memory is still safe to release.
            free_queue_memory(queue_memory);
            let _ = memory::free_frame(request_dma.physical_address);
            rollback(&mapped);
            return Err(error);
        }
    };

    let mut state = VirtioGpuTransport {
        pci_device: gpu,
        common_config: common_address,
        notify_config: notify_region.access_address,
        notify_multiplier: notify.notify_multiplier,
        notify_length: notify_region.length,
        control_queue_size,
        control_notify_offset,
        cursor_queue_size,
        cursor_notify_offset,
        queue_memory,
        request_dma,
        response_dma,
        control_avail_index: 0,
        control_used_index: 0,
        control_queue_ready: false,
        control_busy: false,
        quarantined: false,
        gpu_resource_id: 0,
        gpu_resource_handle: 0,
        gpu_resource_active: false,
        last_used_id: 0,
        last_used_length: 0,
        last_response_type: 0,
        negotiated_features,
    };

    kprintln!(
        "[VIRTIO] Negotiated features: {:#018x}",
        negotiated_features
    );
    kprintln!("[VIRTIO] Queue count: {}", queue_count);
    kprintln!(
        "[VIRTIO] Notify multiplier: {:#x}",
        notify.notify_multiplier
    );
    kprintln!(
        "[VIRTIO] Control queue: size={} notify_off={}",
        control_queue_size,
        control_notify_offset
    );
    kprintln!(
        "[VIRTIO] Cursor queue: size={} notify_off={}",
        cursor_queue_size,
        cursor_notify_offset
    );
    kprintln!("[VIRTIO] PASS: Queue DMA memory allocated, zeroed and address registers verified.");

    // Retain all queue and command DMA pages before allowing device access.
    store_transport(state);

    test_completion_validation()?;
    test_gpu_resource_registry()?;
    if let Err(error) = activate_control_queue(&mut state) {
        let _ = reset_after_transaction_failure(&mut state);
        store_transport(state);
        return Err(error);
    }
    store_transport(state);
    kprintln!("[VIRTIO] PCI bus mastering enabled after all DMA pages were prepared.");

    submit_get_display_info(&mut state, COMPLETION_POLL_LIMIT)?;
    store_transport(state);
    kprintln!("[VIRTIO] PASS: Initial GET_DISPLAY_INFO transaction completed.");

    // Exercise the real timeout/reset/reinitialization path. The valid command
    // is published and notified, but the deliberately zero-length poll budget
    // forces recovery immediately afterward.
    test_timeout_recovery(&mut state)?;
    store_transport(state);

    // A reserved/unknown command must return a protocol error, which is rejected
    // by the same completion validator and followed by a successful reset.
    test_unexpected_response_recovery(&mut state)?;
    store_transport(state);

    // Repeated synchronous submissions reuse descriptors only after completion.
    for _ in 0..4 {
        submit_get_display_info(&mut state, COMPLETION_POLL_LIMIT)?;
    }
    kprintln!("[VIRTIO-TEST] PASS: Four repeated submissions completed without stale used entries or premature descriptor reuse.");
    store_transport(state);

    create_and_present_test_resource(&mut state)?;
    store_transport(state);

    // Validate independent resource IDs and completion-safe backing teardown
    // without detaching or destroying the visible primary scanout resource.
    test_secondary_resource_lifecycle(&mut state)?;
    store_transport(state);
    Ok(())
}
