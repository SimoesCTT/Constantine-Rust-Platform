//! Minimal, bounds-checked ACPI discovery for the D21 interrupt-routing work.
//!
//! This module discovers and validates MADT topology. The separate `apic`
//! module consumes this information to configure xAPIC/IOAPIC routing; the
//! legacy PIC/PIT path remains available as a fallback.

use crate::{hhdm, kprintln};
use core::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering};

const RSDP_REQUEST_ID: [u64; 2] = [0xc5e7_7b6b_397e_7b43, 0x2763_7845_accd_cf3c];
const MAX_TABLE_LENGTH: usize = 1024 * 1024;
const MADT_MIN_LENGTH: usize = 44;

#[repr(C)]
struct RsdpResponse {
    revision: u64,
    address: u64,
}

#[repr(C, align(8))]
struct RsdpRequest {
    id: [u64; 4],
    revision: u64,
    response: *mut RsdpResponse,
}

#[used]
#[link_section = ".limine_requests"]
static mut RSDP_REQUEST: RsdpRequest = RsdpRequest {
    id: [RSDP_REQUEST_ID[0], RSDP_REQUEST_ID[1], 0, 0],
    revision: 0,
    response: core::ptr::null_mut(),
};

const EFI_SYSTEM_TABLE_REQUEST_ID: [u64; 4] = [
    0xc7b1_dd30_df4c_8b88,
    0x0a82_e883_a194_f07b,
    0x5ceb_a516_3eaa_f6d6,
    0x0a69_8161_0cf6_5fcc,
];

#[repr(C)]
struct EfiSystemTableResponse {
    revision: u64,
    address: u64,
}

#[repr(C, align(8))]
struct EfiSystemTableRequest {
    id: [u64; 4],
    revision: u64,
    response: *mut EfiSystemTableResponse,
}

#[used]
#[link_section = ".limine_requests"]
static mut EFI_SYSTEM_TABLE_REQUEST: EfiSystemTableRequest = EfiSystemTableRequest {
    id: EFI_SYSTEM_TABLE_REQUEST_ID,
    revision: 0,
    response: core::ptr::null_mut(),
};

const EFI_ACPI_20_GUID: [u8; 16] = [
    0x71, 0xe8, 0x68, 0x88, 0xf1, 0xe4, 0xd3, 0x11, 0xbc, 0x22, 0x00, 0x80, 0xc7, 0x3c, 0x88, 0x81,
];
const EFI_ACPI_10_GUID: [u8; 16] = [
    0x30, 0x2d, 0x9d, 0xeb, 0x88, 0x2d, 0xd3, 0x11, 0x9a, 0x16, 0x00, 0x90, 0x27, 0x3f, 0xc1, 0x4d,
];

static MADT_FOUND: AtomicU32 = AtomicU32::new(0);
static LOCAL_APIC_ADDRESS: AtomicU64 = AtomicU64::new(0);
static IO_APIC_ADDRESS: AtomicU64 = AtomicU64::new(0);
static IO_APIC_GSI_BASE: AtomicU32 = AtomicU32::new(0);
static IRQ0_GSI: AtomicU32 = AtomicU32::new(0);
static IRQ0_FLAGS: AtomicU32 = AtomicU32::new(0);
static IRQ1_GSI: AtomicU32 = AtomicU32::new(1);
static IRQ1_FLAGS: AtomicU32 = AtomicU32::new(0);
static IRQ12_GSI: AtomicU32 = AtomicU32::new(12);
static IRQ12_FLAGS: AtomicU32 = AtomicU32::new(0);
static ENABLED_CPU_COUNT: AtomicU32 = AtomicU32::new(0);
static MADT_FLAGS: AtomicU32 = AtomicU32::new(0);
static MADT_CPU_COUNT: AtomicUsize = AtomicUsize::new(0);
static MADT_CPU_UIDS: [AtomicU32; crate::cpu::MAX_CPUS] =
    [const { AtomicU32::new(u32::MAX) }; crate::cpu::MAX_CPUS];
static MADT_CPU_APIC_IDS: [AtomicU32; crate::cpu::MAX_CPUS] =
    [const { AtomicU32::new(u32::MAX) }; crate::cpu::MAX_CPUS];

fn checksum_ptr(ptr: *const u8, length: usize) -> bool {
    if ptr.is_null() || length == 0 {
        return false;
    }
    let mut sum = 0u8;
    for index in 0..length {
        sum = sum.wrapping_add(unsafe { core::ptr::read_volatile(ptr.add(index)) });
    }
    sum == 0
}

/// Limine 8.x (base revision 0-2) returns RSDP.address as an HHDM virtual
/// address. Validate that it is in the direct map without adding the offset
/// a second time.
fn hhdm_ptr(address: u64, minimum: usize) -> Result<*const u8, &'static str> {
    if address == 0 || minimum == 0 {
        return Err("Invalid ACPI HHDM pointer range");
    }
    address
        .checked_add(minimum as u64)
        .ok_or("ACPI HHDM pointer range overflow")?;
    let offset = hhdm::offset().ok_or("HHDM is not initialized")?;
    let physical = address
        .checked_sub(offset)
        .ok_or("RSDP pointer is below the HHDM")?;
    let expected = hhdm::phys_to_virt(physical).ok_or("RSDP pointer is outside HHDM")?;
    if expected as u64 != address {
        return Err("RSDP pointer is not an HHDM address");
    }
    Ok(address as *const u8)
}

fn checksum_physical(address: u64, length: usize) -> bool {
    let Ok(ptr) = physical_ptr(address, length) else {
        return false;
    };
    checksum_ptr(ptr, length)
}

/// Normalize firmware-owned pointers that may be left physical by a firmware
/// implementation, while preferring the HHDM form mandated by Limine.
fn hhdm_or_physical_ptr(address: u64, minimum: usize) -> Result<*const u8, &'static str> {
    let offset = hhdm::offset().ok_or("HHDM is not initialized")?;
    if address >= offset {
        hhdm_ptr(address, minimum)
    } else {
        physical_ptr(address, minimum)
    }
}

fn read_u32(ptr: *const u8, offset: usize) -> Option<u32> {
    let field = unsafe { ptr.add(offset).cast::<u32>().read_unaligned() };
    Some(u32::from_le(field))
}

fn read_u64(ptr: *const u8, offset: usize) -> Option<u64> {
    let field = unsafe { ptr.add(offset).cast::<u64>().read_unaligned() };
    Some(u64::from_le(field))
}

fn physical_ptr(address: u64, minimum: usize) -> Result<*const u8, &'static str> {
    if address == 0 || minimum == 0 || address.checked_add(minimum as u64).is_none() {
        return Err("Invalid ACPI physical range");
    }
    let ptr = hhdm::phys_to_virt(address).ok_or("ACPI physical address is outside HHDM")?;
    Ok(ptr as *const u8)
}

fn validate_sdt(
    address: u64,
    expected: Option<[u8; 4]>,
) -> Result<(*const u8, usize), &'static str> {
    let ptr = physical_ptr(address, 36)?;
    let signature = unsafe { core::slice::from_raw_parts(ptr, 4) };
    if let Some(wanted) = expected {
        if signature != &wanted[..] {
            return Err("Unexpected ACPI table signature");
        }
    }
    let length = read_u32(ptr, 4).ok_or("Cannot read ACPI table length")? as usize;
    if !(36..=MAX_TABLE_LENGTH).contains(&length) {
        return Err("ACPI table length is outside supported bounds");
    }
    if !checksum_physical(address, length) {
        return Err("ACPI table checksum failed");
    }
    Ok((ptr, length))
}

fn parse_madt(address: u64) -> Result<(), &'static str> {
    let (madt, length) = validate_sdt(address, Some(*b"APIC"))?;
    if length < MADT_MIN_LENGTH {
        return Err("MADT is shorter than its fixed header");
    }

    let mut lapic = read_u32(madt, 36).ok_or("MADT has no LAPIC address")? as u64;
    let flags = read_u32(madt, 40).ok_or("MADT has no flags")?;
    let mut ioapic_address = 0u64;
    let mut ioapic_gsi_base = 0u32;
    let mut irq0_gsi = 0u32;
    let mut irq0_flags = 0u32;
    let mut irq1_gsi = 1u32;
    let mut irq1_flags = 0u32;
    let mut irq12_gsi = 12u32;
    let mut irq12_flags = 0u32;
    let mut enabled_cpus = 0u32;
    let mut cpu_uids = [u32::MAX; crate::cpu::MAX_CPUS];
    let mut cpu_apic_ids = [u32::MAX; crate::cpu::MAX_CPUS];
    let mut cpu_count = 0usize;
    let mut offset = MADT_MIN_LENGTH;

    while offset < length {
        if length - offset < 2 {
            return Err("Truncated MADT entry header");
        }
        let entry_type = unsafe { core::ptr::read(madt.add(offset)) };
        let entry_length = unsafe { core::ptr::read(madt.add(offset + 1)) } as usize;
        if entry_length < 2 || entry_length > length - offset {
            return Err("MADT entry length is invalid");
        }

        match entry_type {
            // Processor Local APIC: type, length, ACPI UID, APIC ID, flags.
            0 if entry_length >= 8 => {
                let uid = unsafe { core::ptr::read(madt.add(offset + 2)) } as u32;
                let apic_id = unsafe { core::ptr::read(madt.add(offset + 3)) } as u32;
                let cpu_flags = read_u32(madt, offset + 4).unwrap_or(0);
                if cpu_flags & 0x3 != 0 {
                    if cpu_count == crate::cpu::MAX_CPUS {
                        return Err("MADT enabled processor count exceeds AERA CPU capacity");
                    }
                    if cpu_apic_ids[..cpu_count].contains(&apic_id) {
                        return Err("MADT contains duplicate enabled Local APIC IDs");
                    }
                    cpu_uids[cpu_count] = uid;
                    cpu_apic_ids[cpu_count] = apic_id;
                    cpu_count += 1;
                    enabled_cpus = enabled_cpus.saturating_add(1);
                }
            }
            // I/O APIC: type, length, ID, reserved, MMIO address, GSI base.
            1 if entry_length >= 12 => {
                if ioapic_address == 0 {
                    ioapic_address = read_u32(madt, offset + 4).unwrap_or(0) as u64;
                    ioapic_gsi_base = read_u32(madt, offset + 8).unwrap_or(0);
                }
            }
            // Interrupt Source Override: bus, source IRQ, GSI, flags.
            2 if entry_length >= 10 => {
                let bus = unsafe { core::ptr::read(madt.add(offset + 2)) };
                let source = unsafe { core::ptr::read(madt.add(offset + 3)) };
                let gsi = read_u32(madt, offset + 4).unwrap_or(0);
                let flags = unsafe { madt.add(offset + 8).cast::<u16>().read_unaligned() } as u32;
                if bus == 0 && source == 0 {
                    irq0_gsi = gsi;
                    irq0_flags = flags;
                } else if bus == 0 && source == 1 {
                    irq1_gsi = gsi;
                    irq1_flags = flags;
                } else if bus == 0 && source == 12 {
                    irq12_gsi = gsi;
                    irq12_flags = flags;
                }
            }
            // Local APIC Address Override.
            5 if entry_length >= 12 => {
                lapic = read_u64(madt, offset + 4).unwrap_or(lapic);
            }
            // x2APIC processor entries are also counted when enabled.
            9 if entry_length >= 16 => {
                let apic_id = read_u32(madt, offset + 4).unwrap_or(u32::MAX);
                let cpu_flags = read_u32(madt, offset + 8).unwrap_or(0);
                let uid = read_u32(madt, offset + 12).unwrap_or(u32::MAX);
                if cpu_flags & 0x3 != 0 {
                    if cpu_count == crate::cpu::MAX_CPUS {
                        return Err("MADT enabled processor count exceeds AERA CPU capacity");
                    }
                    if cpu_apic_ids[..cpu_count].contains(&apic_id) {
                        return Err("MADT contains duplicate enabled processor APIC IDs");
                    }
                    cpu_uids[cpu_count] = uid;
                    cpu_apic_ids[cpu_count] = apic_id;
                    cpu_count += 1;
                    enabled_cpus = enabled_cpus.saturating_add(1);
                }
            }
            _ => {}
        }
        offset += entry_length;
    }

    if lapic == 0 || ioapic_address == 0 {
        return Err("MADT does not describe both a Local APIC and I/O APIC");
    }

    if cpu_count == 0 {
        return Err("MADT contains no enabled processors");
    }
    for index in 0..cpu_count {
        MADT_CPU_UIDS[index].store(cpu_uids[index], Ordering::Relaxed);
        MADT_CPU_APIC_IDS[index].store(cpu_apic_ids[index], Ordering::Relaxed);
    }
    MADT_CPU_COUNT.store(cpu_count, Ordering::Release);
    LOCAL_APIC_ADDRESS.store(lapic, Ordering::Release);
    IO_APIC_ADDRESS.store(ioapic_address, Ordering::Release);
    IO_APIC_GSI_BASE.store(ioapic_gsi_base, Ordering::Release);
    IRQ0_GSI.store(irq0_gsi, Ordering::Release);
    IRQ0_FLAGS.store(irq0_flags, Ordering::Release);
    IRQ1_GSI.store(irq1_gsi, Ordering::Release);
    IRQ1_FLAGS.store(irq1_flags, Ordering::Release);
    IRQ12_GSI.store(irq12_gsi, Ordering::Release);
    IRQ12_FLAGS.store(irq12_flags, Ordering::Release);
    ENABLED_CPU_COUNT.store(enabled_cpus, Ordering::Release);
    MADT_FLAGS.store(flags, Ordering::Release);
    MADT_FOUND.store(1, Ordering::Release);

    kprintln!("[ACPI] MADT validated: LAPIC={:#010x}, IOAPIC={:#010x}, IOAPIC GSI base={}, IRQ0 GSI={}, IRQ1 GSI={}, enabled CPUs={}",
        lapic, ioapic_address, ioapic_gsi_base, irq0_gsi, irq1_gsi, enabled_cpus);
    Ok(())
}

/// Fallback for firmware/bootloader combinations that omit the direct RSDP
/// response but do expose the UEFI System Table feature. Limine response
/// pointers and EFI configuration-table pointers are HHDM virtual addresses
/// under the requested base revision 2.
fn rsdp_from_efi_configuration_table() -> Result<u64, &'static str> {
    let response = unsafe { core::ptr::addr_of!(EFI_SYSTEM_TABLE_REQUEST.response).read() };
    if response.is_null() {
        return Err("Limine did not provide an EFI System Table response");
    }
    let system_table_address = unsafe { (*response).address };
    let table = hhdm_ptr(system_table_address, 120)?;
    // EFI_SYSTEM_TABLE_SIGNATURE = 0x5453595320494249 ("IBI SYST" in LE).
    if read_u64(table, 0) != Some(0x5453_5953_2049_4249) {
        return Err("EFI System Table signature is invalid");
    }
    let header_size =
        read_u32(table, 12).ok_or("Cannot read EFI System Table header size")? as usize;
    if !(120..=4096).contains(&header_size) {
        return Err("EFI System Table header size is invalid");
    }
    let count = read_u64(table, 104).ok_or("Cannot read EFI configuration table count")?;
    let entries_address =
        read_u64(table, 112).ok_or("Cannot read EFI configuration table pointer")?;
    if count == 0 || count > 256 || entries_address == 0 {
        return Err("EFI configuration table array is empty or outside supported bounds");
    }
    let bytes = usize::try_from(count)
        .ok()
        .and_then(|n| n.checked_mul(24))
        .ok_or("EFI configuration table array size overflow")?;
    let entries = hhdm_or_physical_ptr(entries_address, bytes)?;
    let mut acpi10 = 0u64;
    for index in 0..count as usize {
        let offset = index * 24;
        let guid = unsafe { core::slice::from_raw_parts(entries.add(offset), 16) };
        let vendor_table = read_u64(entries, offset + 16).unwrap_or(0);
        if guid == &EFI_ACPI_20_GUID[..] && vendor_table != 0 {
            let normalized = hhdm_or_physical_ptr(vendor_table, 20)? as u64;
            kprintln!("[ACPI] RSDP recovered from EFI ACPI 2.0 configuration table.");
            return Ok(normalized);
        }
        if guid == &EFI_ACPI_10_GUID[..] && vendor_table != 0 {
            acpi10 = hhdm_or_physical_ptr(vendor_table, 20)? as u64;
        }
    }
    if acpi10 != 0 {
        kprintln!("[ACPI] RSDP recovered from EFI ACPI 1.0 configuration table.");
        return Ok(acpi10);
    }
    Err("EFI configuration table contains no ACPI RSDP entry")
}

/// Discover and validate the ACPI root table and MADT through Limine's RSDP.
/// Safe to call once after HHDM and the physical memory map are initialized.
pub fn init() -> Result<(), &'static str> {
    let response = unsafe { core::ptr::addr_of!(RSDP_REQUEST.response).read() };
    let rsdp_virtual = if response.is_null() {
        kprintln!(
            "[ACPI] Limine RSDP feature returned no response; checking EFI configuration tables."
        );
        rsdp_from_efi_configuration_table()?
    } else {
        let response_revision = unsafe { (*response).revision };
        let address = unsafe { (*response).address };
        kprintln!(
            "[ACPI] Limine RSDP response revision={}, HHDM address={:#018x}",
            response_revision,
            address
        );
        address
    };
    let rsdp = hhdm_ptr(rsdp_virtual, 20)?;
    if unsafe { core::slice::from_raw_parts(rsdp, 8) } != &b"RSD PTR "[..] {
        return Err("Invalid ACPI RSDP signature");
    }
    if !checksum_ptr(rsdp, 20) {
        return Err("ACPI RSDP v1 checksum failed");
    }

    let revision = unsafe { core::ptr::read(rsdp.add(15)) };
    let (root_address, entry_size, expected_signature) = if revision >= 2 {
        let rsdp_length = read_u32(rsdp, 20).ok_or("Cannot read extended RSDP length")? as usize;
        if !(36..=4096).contains(&rsdp_length) || !checksum_ptr(rsdp, rsdp_length) {
            return Err("Extended ACPI RSDP length or checksum is invalid");
        }
        let xsdt = read_u64(rsdp, 24).ok_or("Cannot read XSDT address")?;
        if xsdt != 0 {
            (xsdt, 8usize, *b"XSDT")
        } else {
            (read_u32(rsdp, 16).unwrap_or(0) as u64, 4usize, *b"RSDT")
        }
    } else {
        (read_u32(rsdp, 16).unwrap_or(0) as u64, 4usize, *b"RSDT")
    };

    let (root, root_length) = validate_sdt(root_address, Some(expected_signature))?;
    if root_length < 36 || (root_length - 36) % entry_size != 0 {
        return Err("ACPI root table entry array is malformed");
    }
    let count = (root_length - 36) / entry_size;
    for index in 0..count {
        let offset = 36 + index * entry_size;
        let table_address = if entry_size == 8 {
            read_u64(root, offset).unwrap_or(0)
        } else {
            read_u32(root, offset).unwrap_or(0) as u64
        };
        if table_address == 0 {
            continue;
        }
        let table = physical_ptr(table_address, 4)?;
        if unsafe { core::slice::from_raw_parts(table, 4) } == &b"APIC"[..] {
            parse_madt(table_address)?;
            return Ok(());
        }
    }
    Err("ACPI root table contains no MADT")
}

pub fn madt_available() -> bool {
    MADT_FOUND.load(Ordering::Acquire) != 0
}
pub fn local_apic_address() -> Option<u64> {
    let value = LOCAL_APIC_ADDRESS.load(Ordering::Acquire);
    if value == 0 {
        None
    } else {
        Some(value)
    }
}
pub fn io_apic_address() -> Option<u64> {
    let value = IO_APIC_ADDRESS.load(Ordering::Acquire);
    if value == 0 {
        None
    } else {
        Some(value)
    }
}
pub fn io_apic_gsi_base() -> u32 {
    IO_APIC_GSI_BASE.load(Ordering::Acquire)
}
pub fn irq0_gsi() -> u32 {
    IRQ0_GSI.load(Ordering::Acquire)
}
pub fn irq0_flags() -> u32 {
    IRQ0_FLAGS.load(Ordering::Acquire)
}
pub fn irq1_gsi() -> u32 {
    IRQ1_GSI.load(Ordering::Acquire)
}
pub fn irq1_flags() -> u32 {
    IRQ1_FLAGS.load(Ordering::Acquire)
}
pub fn irq12_gsi() -> u32 {
    IRQ12_GSI.load(Ordering::Acquire)
}
pub fn irq12_flags() -> u32 {
    IRQ12_FLAGS.load(Ordering::Acquire)
}
pub fn enabled_cpu_count() -> u32 {
    ENABLED_CPU_COUNT.load(Ordering::Acquire)
}
pub fn madt_flags() -> u32 {
    MADT_FLAGS.load(Ordering::Acquire)
}

/// Number of enabled processor records retained from the validated MADT.
pub fn madt_cpu_count() -> usize {
    MADT_CPU_COUNT.load(Ordering::Acquire)
}

/// Return one enabled MADT processor as (ACPI processor UID, Local APIC ID).
pub fn madt_cpu_identity(index: usize) -> Option<(u32, u32)> {
    if index >= madt_cpu_count() || index >= crate::cpu::MAX_CPUS {
        return None;
    }
    let uid = MADT_CPU_UIDS[index].load(Ordering::Acquire);
    let apic = MADT_CPU_APIC_IDS[index].load(Ordering::Acquire);
    if uid == u32::MAX || apic == u32::MAX {
        None
    } else {
        Some((uid, apic))
    }
}

/// Verify that a Limine MP entry corresponds to an enabled MADT processor.
pub fn madt_has_cpu(processor_uid: u32, apic_id: u32) -> bool {
    let count = MADT_CPU_COUNT
        .load(Ordering::Acquire)
        .min(crate::cpu::MAX_CPUS);
    (0..count).any(|index| {
        MADT_CPU_UIDS[index].load(Ordering::Acquire) == processor_uid
            && MADT_CPU_APIC_IDS[index].load(Ordering::Acquire) == apic_id
    })
}
