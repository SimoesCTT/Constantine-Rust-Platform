//! xAPIC/IOAPIC routing for BSP PIT IRQ0 plus D24-C/D fixed coordination and D24-E TLB IPIs.
//! The implementation remains xAPIC-only; x2APIC is explicitly rejected. The
//! legacy PIC remains the fallback if ACPI/APIC setup fails.

use crate::{acpi, kprintln};
use core::arch::asm;
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};

const IA32_APIC_BASE: u32 = 0x1B;
const APIC_BASE_MASK: u64 = 0x000f_ffff_ffff_f000;
const APIC_GLOBAL_ENABLE: u64 = 1 << 11;
const APIC_X2_MODE: u64 = 1 << 10;
const LAPIC_VIRTUAL: u64 = 0xffff_a100_0000_0000;
const IOAPIC_VIRTUAL: u64 = 0xffff_a100_0000_1000;
const TIMER_VECTOR: u8 = 0x20;
const SPURIOUS_VECTOR: u8 = 0xff;
pub const SMP_IPI_VECTOR: u8 = 0xf1;
pub const SMP_TLB_IPI_VECTOR: u8 = 0xf2;
/// D24-F cross-core IRQ-save spin-lock contention test.
pub const SMP_LOCK_IPI_VECTOR: u8 = 0xf3;
/// D24-H cross-core ownership-pool contention test.
pub const SMP_OWNERSHIP_IPI_VECTOR: u8 = 0xf4;
/// D24-I physical-frame allocator contention test.
pub const SMP_PMM_IPI_VECTOR: u8 = 0xf5;
/// D24-J address-space/page-table ownership contention test.
pub const SMP_ADDRESS_SPACE_IPI_VECTOR: u8 = 0xf6;
/// D24-K address-space TLB invalidation and lifetime barrier.
pub const SMP_ADDRESS_SPACE_TLB_IPI_VECTOR: u8 = 0xf7;
/// D24-L bounded AP worker wakeup IPI (mailbox work runs outside interrupt context).
pub const SMP_AP_WORK_IPI_VECTOR: u8 = 0xf8;
/// D24-N interrupt-state preservation probe delivered during AP callback execution.
pub const SMP_AP_XSTATE_IPI_VECTOR: u8 = 0xf9;
/// D25 targeted wakeup IPI for APs parked in their interruptible idle loop.
pub const SMP_D25_WAKE_IPI_VECTOR: u8 = 0xfa;
pub const SMP_D26_SCHEDULER_IPI_VECTOR: u8 = 0xfb;
const ICR_DELIVERY_PENDING: u32 = 1 << 12;
const ICR_DELIVERY_TIMEOUT_SPINS: usize = 10_000_000;
const IOAPIC_REG_SELECT: u64 = 0x00;
const IOAPIC_REG_WINDOW: u64 = 0x10;
const IOAPIC_REG_VERSION: u32 = 1;
const IOAPIC_REDIR_BASE: u32 = 0x10;
const IOAPIC_MASKED: u32 = 1 << 16;

static LAPIC_BASE: AtomicU64 = AtomicU64::new(0);
static IOAPIC_BASE: AtomicU64 = AtomicU64::new(0);
static ACTIVE: AtomicBool = AtomicBool::new(false);
static IOAPIC_REDIRECTIONS: AtomicU64 = AtomicU64::new(0);
static IOAPIC_GSI_BASE: AtomicU64 = AtomicU64::new(0);
static BSP_APIC_ID: AtomicU64 = AtomicU64::new(0);

/// Report whether the xAPIC/IOAPIC route was fully initialized.
///
/// The flag is published only after the Local APIC is enabled, the IOAPIC
/// redirection entry is validated and unmasked, and the legacy PICs are
/// masked. Until then callers must use the PIC/PIT fallback.
#[inline]
pub fn using_apic() -> bool {
    ACTIVE.load(Ordering::Acquire)
}

unsafe fn read_msr(msr: u32) -> u64 {
    let low: u32;
    let high: u32;
    asm!("rdmsr", in("ecx") msr, out("eax") low, out("edx") high, options(nomem, nostack));
    ((high as u64) << 32) | low as u64
}

unsafe fn write_msr(msr: u32, value: u64) {
    asm!(
        "wrmsr",
        in("ecx") msr,
        in("eax") value as u32,
        in("edx") (value >> 32) as u32,
        options(nomem, nostack)
    );
}

#[inline]
unsafe fn lapic_read(offset: u64) -> u32 {
    core::ptr::read_volatile((LAPIC_BASE.load(Ordering::Relaxed) + offset) as *const u32)
}

#[inline]
unsafe fn lapic_write(offset: u64, value: u32) {
    core::ptr::write_volatile(
        (LAPIC_BASE.load(Ordering::Relaxed) + offset) as *mut u32,
        value,
    );
}

/// Mask local LVT sources that AERA has not assigned to a per-CPU handler.
/// Optional/unsupported LVT registers are reserved and read as zero on
/// processors that do not implement them.
unsafe fn mask_unused_local_lvts() {
    for offset in [0x320u64, 0x330, 0x340, 0x350, 0x360, 0x370] {
        let value = lapic_read(offset);
        lapic_write(offset, value | (1 << 16));
    }
    lapic_write(0x370, (1 << 16) | 0xfe);
}

#[inline]
unsafe fn ioapic_read(register: u32) -> u32 {
    let base = IOAPIC_BASE.load(Ordering::Relaxed);
    core::ptr::write_volatile((base + IOAPIC_REG_SELECT) as *mut u32, register);
    core::ptr::read_volatile((base + IOAPIC_REG_WINDOW) as *const u32)
}

#[inline]
unsafe fn ioapic_write(register: u32, value: u32) {
    let base = IOAPIC_BASE.load(Ordering::Relaxed);
    core::ptr::write_volatile((base + IOAPIC_REG_SELECT) as *mut u32, register);
    core::ptr::write_volatile((base + IOAPIC_REG_WINDOW) as *mut u32, value);
}

fn isa_polarity_trigger(flags: u32) -> Result<u32, &'static str> {
    let polarity = flags & 0x3;
    let trigger = (flags >> 2) & 0x3;
    if polarity == 2 || trigger == 2 {
        return Err("MADT ISA IRQ override uses reserved polarity/trigger flags");
    }
    // Conforming ISA source defaults are active-high and edge-triggered.
    let mut low = 0u32;
    if polarity == 3 {
        low |= 1 << 13;
    }
    if trigger == 3 {
        low |= 1 << 15;
    }
    Ok(low)
}

/// Enable xAPIC and route PIT IRQ0 through the first MADT I/O APIC.
/// Caller must have IF clear and `vm::init` completed.
pub unsafe fn init() -> Result<(), &'static str> {
    let cpu_features = core::arch::x86_64::__cpuid(1);
    if cpu_features.edx & (1 << 9) == 0 {
        return Err("CPU does not advertise a Local APIC");
    }
    if !acpi::madt_available() {
        return Err("No validated MADT topology is available");
    }
    let lapic_physical = acpi::local_apic_address().ok_or("MADT has no Local APIC address")?;
    let ioapic_physical = acpi::io_apic_address().ok_or("MADT has no I/O APIC address")?;
    if lapic_physical & !APIC_BASE_MASK != 0 {
        return Err("Local APIC physical address exceeds IA32_APIC_BASE width");
    }
    if lapic_physical & 0xfff != 0 || ioapic_physical & 0xfff != 0 {
        return Err("APIC MMIO address is not page-aligned");
    }

    let old_apic_base = read_msr(IA32_APIC_BASE);
    if old_apic_base & APIC_X2_MODE != 0 {
        return Err("x2APIC mode is active; this milestone supports xAPIC MMIO only");
    }

    crate::vm::map_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096)?;
    if let Err(error) = crate::vm::map_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096) {
        let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
        return Err(error);
    }
    LAPIC_BASE.store(LAPIC_VIRTUAL, Ordering::Release);
    IOAPIC_BASE.store(IOAPIC_VIRTUAL, Ordering::Release);

    // Preflight the I/O APIC route while the legacy PIC is still untouched.
    let version = ioapic_read(IOAPIC_REG_VERSION);
    if version == u32::MAX || version & 0xff == 0 {
        let _ = crate::vm::unmap_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096);
        let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
        return Err("I/O APIC version register is invalid");
    }
    let redirection_count = ((version >> 16) & 0xff) + 1;
    let gsi_base = acpi::io_apic_gsi_base();
    let irq_gsi = acpi::irq0_gsi();
    let index = match irq_gsi.checked_sub(gsi_base) {
        Some(value) if value < redirection_count => value,
        _ => {
            let _ = crate::vm::unmap_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096);
            let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
            return Err("IRQ0 GSI is outside the I/O APIC redirection range");
        }
    };
    let electrical = match isa_polarity_trigger(acpi::irq0_flags()) {
        Ok(value) => value,
        Err(error) => {
            let _ = crate::vm::unmap_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096);
            let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
            return Err(error);
        }
    };

    // Enable the local APIC only after all fallible route validation is done.
    let new_apic_base =
        (old_apic_base & !APIC_BASE_MASK) | (lapic_physical & APIC_BASE_MASK) | APIC_GLOBAL_ENABLE;
    write_msr(IA32_APIC_BASE, new_apic_base);
    let apic_base_readback = read_msr(IA32_APIC_BASE);
    if apic_base_readback & APIC_GLOBAL_ENABLE == 0
        || apic_base_readback & APIC_BASE_MASK != lapic_physical
    {
        write_msr(IA32_APIC_BASE, old_apic_base);
        let _ = crate::vm::unmap_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096);
        let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
        return Err("CPU did not enable the Local APIC");
    }

    // Enable the local APIC software interface and suppress unused local LVTs.
    lapic_write(0x80, 0); // Task Priority Register.
    mask_unused_local_lvts();
    lapic_write(0xf0, (1 << 8) | SPURIOUS_VECTOR as u32);
    if lapic_read(0xf0) & 0x1ff != ((1 << 8) | SPURIOUS_VECTOR as u32) {
        write_msr(IA32_APIC_BASE, old_apic_base);
        let _ = crate::vm::unmap_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096);
        let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
        return Err("Local APIC software-enable readback failed");
    }
    let lapic_id = (lapic_read(0x20) >> 24) & 0xff;
    IOAPIC_REDIRECTIONS.store(redirection_count as u64, Ordering::Release);
    IOAPIC_GSI_BASE.store(gsi_base as u64, Ordering::Release);
    BSP_APIC_ID.store(lapic_id as u64, Ordering::Release);

    // Keep all pins masked except the explicit PIT IRQ0 route installed below.
    for pin in 0..redirection_count {
        let low_register = IOAPIC_REDIR_BASE + pin * 2;
        let low = ioapic_read(low_register);
        ioapic_write(low_register, low | IOAPIC_MASKED);
    }

    let low_register = IOAPIC_REDIR_BASE + index * 2;
    let high_register = low_register + 1;
    let low_masked = TIMER_VECTOR as u32 | electrical | IOAPIC_MASKED;
    ioapic_write(low_register, low_masked);
    ioapic_write(high_register, lapic_id << 24);
    let readback_low = ioapic_read(low_register);
    let readback_high = ioapic_read(high_register);
    let route_fields = 0xff | (1 << 13) | (1 << 15) | IOAPIC_MASKED;
    if readback_low & route_fields != low_masked || (readback_high >> 24) & 0xff != lapic_id {
        write_msr(IA32_APIC_BASE, old_apic_base);
        let _ = crate::vm::unmap_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096);
        let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
        return Err("I/O APIC redirection readback failed");
    }
    ioapic_write(low_register, low_masked & !IOAPIC_MASKED);
    if ioapic_read(low_register) & IOAPIC_MASKED != 0 {
        ioapic_write(low_register, low_masked);
        write_msr(IA32_APIC_BASE, old_apic_base);
        let _ = crate::vm::unmap_mmio_range(IOAPIC_VIRTUAL, ioapic_physical, 4096);
        let _ = crate::vm::unmap_mmio_range(LAPIC_VIRTUAL, lapic_physical, 4096);
        return Err("I/O APIC refused to unmask the PIT route");
    }

    // Only after the I/O APIC route is live do we mask both legacy PICs.
    crate::pic::mask_all();
    ACTIVE.store(true, Ordering::Release);
    kprintln!(
        "[APIC] xAPIC enabled: LAPIC ID={}, IOAPIC version={:#x}, redirections={}",
        lapic_id,
        version,
        redirection_count
    );
    kprintln!(
        "[APIC] PIT IRQ0 routed: GSI {} -> vector {:#x}, destination LAPIC {}.",
        irq_gsi,
        TIMER_VECTOR,
        lapic_id
    );
    Ok(())
}

/// Route a validated ISA interrupt source through the already active I/O APIC.
/// The caller keeps CPU interrupts disabled until the device is initialized.
pub unsafe fn route_isa_irq(gsi: u32, flags: u32, vector: u8) -> Result<(), &'static str> {
    if !using_apic() {
        return Err("I/O APIC is not active");
    }
    if vector < 0x20 || vector >= 0xf0 || vector == SPURIOUS_VECTOR {
        return Err("ISA IRQ vector is outside the device interrupt range");
    }
    if gsi == acpi::irq0_gsi() {
        return Err("Device IRQ GSI conflicts with the active PIT route");
    }
    let gsi_base = IOAPIC_GSI_BASE.load(Ordering::Acquire) as u32;
    let count = IOAPIC_REDIRECTIONS.load(Ordering::Acquire) as u32;
    let index = gsi
        .checked_sub(gsi_base)
        .filter(|value| *value < count)
        .ok_or("ISA IRQ GSI is outside the active I/O APIC range")?;
    let electrical = isa_polarity_trigger(flags)?;
    let low_register = IOAPIC_REDIR_BASE + index * 2;
    let high_register = low_register + 1;
    let lapic_id = BSP_APIC_ID.load(Ordering::Acquire) as u32;
    let low_masked = vector as u32 | electrical | IOAPIC_MASKED;
    ioapic_write(low_register, low_masked);
    ioapic_write(high_register, lapic_id << 24);
    let readback_low = ioapic_read(low_register);
    let readback_high = ioapic_read(high_register);
    let route_fields = 0xff | (1 << 13) | (1 << 15) | IOAPIC_MASKED;
    if readback_low & route_fields != low_masked || (readback_high >> 24) & 0xff != lapic_id {
        return Err("I/O APIC device route readback failed");
    }
    ioapic_write(low_register, low_masked & !IOAPIC_MASKED);
    if ioapic_read(low_register) & IOAPIC_MASKED != 0 {
        ioapic_write(low_register, low_masked);
        return Err("I/O APIC refused to unmask the device route");
    }
    Ok(())
}

/// Initialize the AP-local xAPIC MSR and local-vector state after the BSP has
/// mapped the shared LAPIC MMIO window and installed the IOAPIC route.
pub unsafe fn init_ap_local(expected_apic_id: u32) -> Result<(), &'static str> {
    if !using_apic() {
        return Err("BSP Local APIC/IOAPIC route is not active");
    }
    let physical = acpi::local_apic_address().ok_or("MADT Local APIC address is unavailable")?;
    let old = read_msr(IA32_APIC_BASE);
    if old & APIC_X2_MODE != 0 {
        return Err("AP entered with x2APIC enabled; D24 currently requires xAPIC");
    }
    let configured = (old & !APIC_BASE_MASK) | (physical & APIC_BASE_MASK) | APIC_GLOBAL_ENABLE;
    write_msr(IA32_APIC_BASE, configured);
    let observed = read_msr(IA32_APIC_BASE);
    if observed & APIC_GLOBAL_ENABLE == 0 || observed & APIC_BASE_MASK != physical {
        return Err("AP failed to enable the expected xAPIC physical base");
    }
    lapic_write(0x80, 0);
    mask_unused_local_lvts();
    lapic_write(0xf0, (1 << 8) | SPURIOUS_VECTOR as u32);
    if lapic_read(0xf0) & 0x1ff != ((1 << 8) | SPURIOUS_VECTOR as u32) {
        return Err("AP Local APIC software-enable readback failed");
    }
    let observed_id = (lapic_read(0x20) >> 24) & 0xff;
    if observed_id != expected_apic_id {
        return Err("AP Local APIC ID register differs from the expected ID");
    }
    Ok(())
}

/// Send one physical-destination xAPIC NMI (ICR delivery mode 100b).
/// The destination must be an already-online CPU with its full AERA IDT,
/// private TSS.IST2 and GS-based CpuLocal pointer installed. Callers must not
/// invoke this from interrupt context. NMI has no vector;
/// the low ICR vector bits are therefore left zero. Delivery-status polling is
/// bounded exactly like the fixed-IPI path.
pub fn send_nmi(destination_apic_id: u32) -> Result<(), &'static str> {
    if !using_apic() {
        return Err("Local APIC is not active");
    }
    if destination_apic_id > 0xff {
        return Err("xAPIC NMI destination exceeds the 8-bit APIC ID field");
    }
    let destination_online = (0..crate::cpu::MAX_CPUS).any(|index| {
        crate::cpu::lifecycle(index) == Some(crate::cpu::CpuLifecycle::Online)
            && crate::cpu::by_index(index).and_then(|local| local.apic_id())
                == Some(destination_apic_id)
    });
    if !destination_online {
        return Err("xAPIC NMI destination is not a registered online AERA CPU");
    }
    unsafe {
        let mut ready = false;
        for _ in 0..ICR_DELIVERY_TIMEOUT_SPINS {
            if lapic_read(0x300) & ICR_DELIVERY_PENDING == 0 {
                ready = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !ready {
            return Err("Local APIC ICR remained busy before NMI submission");
        }
        lapic_write(0x310, destination_apic_id << 24);
        core::sync::atomic::fence(Ordering::SeqCst);
        // Delivery mode 100b = NMI; physical destination, edge-triggered.
        lapic_write(0x300, 4 << 8);
        let mut delivered = false;
        for _ in 0..ICR_DELIVERY_TIMEOUT_SPINS {
            if lapic_read(0x300) & ICR_DELIVERY_PENDING == 0 {
                delivered = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !delivered {
            return Err("Local APIC NMI delivery did not complete before timeout");
        }
    }
    Ok(())
}

/// Send one fixed, physical-destination xAPIC IPI. The caller must target an
/// already-online CPU and must not invoke this from interrupt context. The
/// delivery-status bit is polled with a finite bound so a failed APIC cannot
/// wedge the BSP indefinitely.
pub fn send_fixed_ipi(destination_apic_id: u32, vector: u8) -> Result<(), &'static str> {
    if !using_apic() {
        return Err("Local APIC is not active");
    }
    if destination_apic_id > 0xff {
        return Err("xAPIC IPI destination exceeds the 8-bit APIC ID field");
    }
    if vector < 0x10 || vector == SPURIOUS_VECTOR {
        return Err("IPI vector is outside the permitted fixed-interrupt range");
    }
    unsafe {
        let mut ready = false;
        for _ in 0..ICR_DELIVERY_TIMEOUT_SPINS {
            if lapic_read(0x300) & ICR_DELIVERY_PENDING == 0 {
                ready = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !ready {
            return Err("Local APIC ICR remained busy before IPI submission");
        }
        lapic_write(0x310, destination_apic_id << 24);
        core::sync::atomic::fence(Ordering::SeqCst);
        lapic_write(0x300, vector as u32);
        let mut delivered = false;
        for _ in 0..ICR_DELIVERY_TIMEOUT_SPINS {
            if lapic_read(0x300) & ICR_DELIVERY_PENDING == 0 {
                delivered = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !delivered {
            return Err("Local APIC ICR delivery did not complete before timeout");
        }
    }
    Ok(())
}

/// Acknowledge a delivered fixed xAPIC interrupt. No PIC EOI is sent on this path.
#[inline]
pub fn eoi() {
    if using_apic() {
        unsafe {
            lapic_write(0xb0, 0);
        }
    }
}
