use crate::{hhdm, idt, kprintln, memory, paging};

extern "C" {
    static __text_start: u8;
    static __text_end: u8;
    static __rodata_start: u8;
    static __rodata_end: u8;
    static __data_start: u8;
    static __data_end: u8;
    static __bss_start: u8;
    static __bss_end: u8;
}

const PAGE_SIZE: u64 = 4096;
const ADDRESS_MASK: u64 = 0x000f_ffff_ffff_f000;

const PRESENT: u64 = 1 << 0;
const WRITABLE: u64 = 1 << 1;
const USER: u64 = 1 << 2;
const HUGE_PAGE: u64 = 1 << 7;
const NX: u64 = 1 << 63;

// 4 KiB PTE cache attributes.
const PAGE_WRITE_THROUGH: u64 = 1 << 3;
const PAGE_CACHE_DISABLE: u64 = 1 << 4;
const PTE_PAT: u64 = 1 << 7;

// PAT index 3: PWT=1, PCD=1, PAT=0 => uncacheable (UC).
const MMIO_CACHE_ATTRIBUTES: u64 = PAGE_WRITE_THROUGH | PAGE_CACHE_DISABLE;

const CR0_WRITE_PROTECT: u64 = 1 << 16;
const EFER_MSR: u32 = 0xC000_0080;
const EFER_NXE: u64 = 1 << 11;

const TEST_VIRTUAL_ADDRESS: u64 = 0xffff_9000_0000_0000;
const TEST_VALUE: u64 = 0xA3EA_2026_CAFE_BEEF;

// Deliberately attempt a write to a read-only page.
// Recovery resumes at the RET immediately after the faulting store.
core::arch::global_asm!(
    r#"
    .section .text
    .code64
    .global aera_test_ro_write
aera_test_ro_write:
    mov qword ptr [rdi], rsi
    .global aera_test_ro_write_resume
aera_test_ro_write_resume:
    ret

    .global aera_test_nx_jump
aera_test_nx_jump:
    jmp rdi
    .global aera_test_nx_jump_resume
aera_test_nx_jump_resume:
    ret
"#
);

extern "C" {
    fn aera_test_ro_write(address: *mut u64, value: u64);
    static aera_test_ro_write_resume: u8;
    fn aera_test_nx_jump(address: *const u8);
    static aera_test_nx_jump_resume: u8;
}

#[derive(Clone, Copy)]
pub struct PageFlags {
    pub writable: bool,
    pub executable: bool,
}

const TEST_FLAGS: PageFlags = PageFlags {
    writable: true,
    executable: false,
};

fn is_canonical(address: u64) -> bool {
    let upper = address >> 48;
    let sign = (address >> 47) & 1;

    (sign == 0 && upper == 0) || (sign == 1 && upper == 0xffff)
}

fn read_efer() -> u64 {
    let low: u32;
    let high: u32;

    unsafe {
        core::arch::asm!(
            "rdmsr",
            in("ecx") EFER_MSR,
            out("eax") low,
            out("edx") high,
            options(nomem, nostack, preserves_flags)
        );
    }

    ((high as u64) << 32) | low as u64
}

const IA32_PAT: u32 = 0x277;

// PAT entries, from index 0 to 7:
// WB, WT, UC-, UC, WB, WT, UC-, UC.
const AERA_PAT_LAYOUT: u64 = 0x0007_0406_0007_0406;
const PAT_UC_INDEX: u64 = 3;

fn read_pat() -> u64 {
    let low: u32;
    let high: u32;

    unsafe {
        core::arch::asm!(
            "rdmsr",
            in("ecx") IA32_PAT,
            out("eax") low,
            out("edx") high,
            options(nomem, nostack, preserves_flags)
        );
    }

    ((high as u64) << 32) | low as u64
}

fn initialize_pat() -> Result<(), &'static str> {
    let features = core::arch::x86_64::__cpuid(1);

    // CPUID.01H:EDX[16] advertises PAT support.
    if features.edx & (1 << 16) == 0 {
        return Err("CPU does not support the Page Attribute Table");
    }

    let current = read_pat();

    if current != AERA_PAT_LAYOUT {
        // Flush cached data before changing memory-type interpretation.
        unsafe {
            core::arch::asm!("wbinvd", options(nostack, preserves_flags));
            core::arch::asm!("mfence", options(nostack, preserves_flags));

            core::arch::asm!(
                "wrmsr",
                in("ecx") IA32_PAT,
                in("eax") AERA_PAT_LAYOUT as u32,
                in("edx") (AERA_PAT_LAYOUT >> 32) as u32,
                options(nostack, preserves_flags)
            );

            core::arch::asm!("mfence", options(nostack, preserves_flags));
            core::arch::asm!("wbinvd", options(nostack, preserves_flags));
        }
    }

    if read_pat() != AERA_PAT_LAYOUT {
        return Err("PAT layout read-back verification failed");
    }

    flush_all_tlb();

    Ok(())
}

fn enable_cpu_memory_protection() -> Result<(), &'static str> {
    // Confirm that the processor implements the extended CPUID leaf.
    let max_leaf = core::arch::x86_64::__cpuid(0x8000_0000).eax;

    if max_leaf < 0x8000_0001 {
        return Err("Extended CPUID is unavailable");
    }

    // CPUID 0x80000001 EDX bit 20 advertises NX support.
    let features = core::arch::x86_64::__cpuid(0x8000_0001);

    if features.edx & (1 << 20) == 0 {
        return Err("CPU does not support NX");
    }

    // Enable EFER.NXE before installing any NX page-table entries.
    let mut efer = read_efer();

    if efer & EFER_NXE == 0 {
        efer |= EFER_NXE;

        unsafe {
            core::arch::asm!(
                "wrmsr",
                in("ecx") EFER_MSR,
                in("eax") efer as u32,
                in("edx") (efer >> 32) as u32,
                options(nomem, nostack, preserves_flags)
            );
        }
    }

    if read_efer() & EFER_NXE == 0 {
        return Err("Could not enable EFER.NXE");
    }

    // Enable supervisor-mode write protection.
    let cr0: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr0",
            out(reg) cr0,
            options(nomem, nostack, preserves_flags)
        );
    }

    if cr0 & CR0_WRITE_PROTECT == 0 {
        let protected_cr0 = cr0 | CR0_WRITE_PROTECT;

        unsafe {
            core::arch::asm!(
                "mov cr0, {}",
                in(reg) protected_cr0,
                options(nostack, preserves_flags)
            );
        }
    }

    let verified_cr0: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr0",
            out(reg) verified_cr0,
            options(nomem, nostack, preserves_flags)
        );
    }

    if verified_cr0 & CR0_WRITE_PROTECT == 0 {
        return Err("Could not enable CR0.WP");
    }

    Ok(())
}

fn table_entry(table_physical: u64, index: usize) -> Result<*mut u64, &'static str> {
    if index >= 512 {
        return Err("Invalid page-table index");
    }

    let offset = (index as u64)
        .checked_mul(8)
        .ok_or("Page-table offset overflow")?;

    let physical = table_physical
        .checked_add(offset)
        .ok_or("Page-table address overflow")?;

    let virtual_address =
        hhdm::phys_to_virt(physical).ok_or("Page-table frame is not HHDM accessible")?;

    Ok(virtual_address.cast::<u64>())
}

/// Enforce supervisor-only access for every upper-half PML4 subtree.
///
/// Limine/firmware page tables may leave U/S set on a high-half root entry.
/// Although the kernel address-space clone clears these bits, the boot root
/// must be hardened too: otherwise the HHDM can remain user-accessible and
/// MMIO alias teardown correctly refuses to modify that hierarchy. Upper-half
/// mappings are kernel-owned by AERA, so clearing U/S at PML4 is the safe,
/// architectural way to make every descendant supervisor-only.
fn enforce_kernel_half_supervisor() -> Result<usize, &'static str> {
    let cr3: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    let pml4_physical = cr3 & ADDRESS_MASK;
    if pml4_physical == 0 {
        return Err("Invalid active PML4 address while hardening kernel half");
    }

    let mut hardened = 0usize;
    for index in 256..512 {
        let pointer = table_entry(pml4_physical, index)?;
        let entry = unsafe { core::ptr::read_volatile(pointer) };
        if entry & PRESENT != 0 && entry & USER != 0 {
            unsafe {
                core::ptr::write_volatile(pointer, entry & !USER);
            }
            hardened += 1;
        }
    }

    if hardened != 0 {
        flush_all_tlb();
    }

    for index in 256..512 {
        let pointer = table_entry(pml4_physical, index)?;
        let entry = unsafe { core::ptr::read_volatile(pointer) };
        if entry & PRESENT != 0 && entry & USER != 0 {
            return Err("Upper-half PML4 entry remains user-accessible");
        }
    }

    Ok(hardened)
}

/// Disable instruction execution through the HHDM direct-map alias.
///
/// The high-half kernel mapping remains unchanged. Only the HHDM PML4
/// entry is modified, making every mapping beneath it non-executable.
fn protect_hhdm_nx() -> Result<(), &'static str> {
    let hhdm_base = hhdm::offset().ok_or("HHDM offset unavailable")?;

    let pml4_index = ((hhdm_base >> 39) & 0x1ff) as usize;

    let cr3: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    let pml4_physical = cr3 & ADDRESS_MASK;
    if pml4_physical == 0 {
        return Err("Invalid PML4 address");
    }

    let entry_pointer = table_entry(pml4_physical, pml4_index)?;
    let entry = unsafe { core::ptr::read_volatile(entry_pointer) };

    if entry & PRESENT == 0 {
        return Err("HHDM PML4 entry is not present");
    }

    // NX is effective at every level when EFER.NXE is enabled.
    unsafe {
        core::ptr::write_volatile(entry_pointer, entry | NX);
    }

    // Flush cached translations, including global entries when PGE is set.
    let cr4: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr4",
            out(reg) cr4,
            options(nomem, nostack, preserves_flags)
        );
    }

    if cr4 & (1 << 7) != 0 {
        unsafe {
            core::arch::asm!(
                "mov cr4, {}",
                in(reg) (cr4 & !(1 << 7)),
                options(nostack, preserves_flags)
            );
            core::arch::asm!(
                "mov cr4, {}",
                in(reg) cr4,
                options(nostack, preserves_flags)
            );
        }
    } else {
        unsafe {
            core::arch::asm!(
                "mov cr3, {}",
                in(reg) cr3,
                options(nostack, preserves_flags)
            );
        }
    }

    // Verify the effective permission through the page-table walker.
    let test_address = hhdm_base
        .checked_add(0x0010_0000)
        .ok_or("HHDM verification address overflow")?;

    let mapping = paging::inspect(test_address).ok_or("HHDM verification mapping not found")?;

    if mapping.executable {
        return Err("HHDM remains executable after NX update");
    }

    Ok(())
}

/// Flush translations on the CPU executing this function.
pub(crate) fn flush_current_cpu_tlb() {
    flush_all_tlb();
}

/// Commit global HHDM NX after the AP has entered AERA-owned code.
pub(crate) fn finalize_hhdm_nx_after_ap_ready() -> Result<(), &'static str> {
    if crate::cpu::online_count() != 1 {
        return Err("Unexpected online CPU count at HHDM NX commit");
    }

    protect_hhdm_nx()?;

    let data_start = core::ptr::addr_of!(__data_start) as u64;
    let bss_start = core::ptr::addr_of!(__bss_start) as u64;

    for (name, virtual_address) in [(".data", data_start), (".bss", bss_start)] {
        let kernel_mapping =
            paging::inspect(virtual_address).ok_or("Kernel writable section is not mapped")?;

        let alias = hhdm_base_for_check(kernel_mapping.physical_address)?;

        let alias_mapping =
            paging::inspect(alias).ok_or("Writable section HHDM alias is missing")?;

        if !kernel_mapping.writable
            || kernel_mapping.executable
            || !alias_mapping.writable
            || alias_mapping.executable
        {
            return Err("Writable data/BSS HHDM alias is not writable and NX");
        }

        kprintln!("[VM] {} HHDM alias verified writable and NX.", name);
    }

    kprintln!("[VM-D24B] PASS: Global HHDM NX committed and BSP translations flushed.");

    Ok(())
}

pub(crate) fn allocate_zeroed_frame() -> Result<u64, &'static str> {
    let physical = memory::allocate_frame().ok_or("Physical frame allocator exhausted")?;

    let virtual_address =
        hhdm::phys_to_virt(physical).ok_or("Allocated frame is not HHDM accessible")?;

    unsafe {
        core::ptr::write_bytes(virtual_address, 0, PAGE_SIZE as usize);
    }

    Ok(physical)
}

/// Creates an inactive address space with the kernel half preserved.
///
/// The lower canonical half is left empty for future user mappings.
/// Upper-half PML4 entries are shared, with USER cleared at the root.
pub fn create_kernel_address_space() -> Result<u64, &'static str> {
    let current_root = crate::address_space::kernel_root()?;

    if current_root == 0 || current_root & (PAGE_SIZE - 1) != 0 {
        return Err("Invalid active PML4 root");
    }

    // Validate the source hierarchy before allocating a new root.
    for index in 256..512 {
        let pointer = table_entry(current_root, index)?;
        let entry = unsafe { core::ptr::read_volatile(pointer) };

        if entry & PRESENT != 0 && entry & HUGE_PAGE != 0 {
            return Err("Invalid huge-page flag in PML4 entry");
        }
    }

    let new_root = allocate_zeroed_frame()?;

    for index in 256..512 {
        let source = table_entry(current_root, index)?;
        let destination = table_entry(new_root, index)?;

        let entry = unsafe { core::ptr::read_volatile(source) };

        // Force the entire shared upper-half subtree to supervisor-only.
        let kernel_entry = entry & !USER;

        unsafe {
            core::ptr::write_volatile(destination, kernel_entry);
        }
    }

    Ok(new_root)
}

fn get_or_create_table(parent_physical: u64, index: usize) -> Result<u64, &'static str> {
    let entry_pointer = table_entry(parent_physical, index)?;

    let entry = unsafe { core::ptr::read_volatile(entry_pointer) };

    if entry & PRESENT != 0 {
        if entry & HUGE_PAGE != 0 {
            return Err("Existing huge-page mapping conflicts");
        }

        return Ok(entry & ADDRESS_MASK);
    }

    let child_physical = allocate_zeroed_frame()?;

    // Supervisor-only, writable intermediate table.
    // Leaf entries control the final page permissions.
    unsafe {
        core::ptr::write_volatile(entry_pointer, child_physical | PRESENT | WRITABLE);
    }

    Ok(child_physical)
}

/// Installs a supervisor-only 4 KiB mapping.
///
/// `writable` controls the leaf write permission.
/// `executable = false` sets the leaf NX bit.
/// User-accessible mappings are deliberately not supported here.
fn map_4k_with_attributes(
    virtual_address: u64,
    physical_address: u64,
    flags: PageFlags,
    leaf_attributes: u64,
) -> Result<(), &'static str> {
    if leaf_attributes & !(PAGE_WRITE_THROUGH | PAGE_CACHE_DISABLE | PTE_PAT) != 0 {
        return Err("Unsupported leaf page attributes");
    }
    if !is_canonical(virtual_address) {
        return Err("Non-canonical virtual address");
    }

    if virtual_address & (PAGE_SIZE - 1) != 0 {
        return Err("Virtual address is not page aligned");
    }

    if physical_address & (PAGE_SIZE - 1) != 0 {
        return Err("Physical address is not page aligned");
    }

    if physical_address & !ADDRESS_MASK != 0 {
        return Err("Physical address exceeds supported address width");
    }

    let cr4: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr4",
            out(reg) cr4,
            options(nomem, nostack, preserves_flags)
        );
    }

    if cr4 & (1 << 12) != 0 {
        return Err("Five-level paging is not supported");
    }

    let cr3: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    let pml4_physical = cr3 & ADDRESS_MASK;

    if pml4_physical == 0 {
        return Err("Invalid active PML4 address");
    }

    let pml4_index = ((virtual_address >> 39) & 0x1ff) as usize;
    let pdpt_index = ((virtual_address >> 30) & 0x1ff) as usize;
    let pd_index = ((virtual_address >> 21) & 0x1ff) as usize;
    let pt_index = ((virtual_address >> 12) & 0x1ff) as usize;

    let pdpt_physical = get_or_create_table(pml4_physical, pml4_index)?;

    let pd_physical = get_or_create_table(pdpt_physical, pdpt_index)?;

    let pt_physical = get_or_create_table(pd_physical, pd_index)?;

    let pte_pointer = table_entry(pt_physical, pt_index)?;

    let existing = unsafe { core::ptr::read_volatile(pte_pointer) };

    if existing & PRESENT != 0 {
        return Err("Virtual address is already mapped");
    }

    let mut entry = physical_address | PRESENT | leaf_attributes;

    if flags.writable {
        entry |= WRITABLE;
    }

    if !flags.executable {
        entry |= NX;
    }

    // U/S remains clear: this is a supervisor-only mapping.
    if entry & USER != 0 {
        return Err("User mappings are not supported");
    }

    unsafe {
        core::ptr::write_volatile(pte_pointer, entry);

        core::arch::asm!(
            "invlpg [{}]",
            in(reg) virtual_address,
            options(nostack, preserves_flags)
        );
    }

    // D24-E: the AP shares the kernel page tables but has a private TLB.
    // Complete the remote invalidation before reporting the mapping installed.
    crate::smp::remote_tlb_shootdown(virtual_address)?;

    Ok(())
}

/// Replace the physical frame of one existing supervisor-only 4 KiB
/// mapping and invalidate only the local TLB. This deliberately omits the
/// remote shootdown and is restricted to the D24-E stale-translation test.
pub(crate) fn replace_4k_for_tlb_self_test(
    virtual_address: u64,
    expected_physical: u64,
    replacement_physical: u64,
) -> Result<(), &'static str> {
    if !is_canonical(virtual_address)
        || virtual_address & (PAGE_SIZE - 1) != 0
        || expected_physical & (PAGE_SIZE - 1) != 0
        || replacement_physical & (PAGE_SIZE - 1) != 0
        || replacement_physical & !ADDRESS_MASK != 0
    {
        return Err("D24-E test remap received an invalid address");
    }

    let cr3: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }
    let pml4 = cr3 & ADDRESS_MASK;
    let pml4_index = ((virtual_address >> 39) & 0x1ff) as usize;
    let pdpt_index = ((virtual_address >> 30) & 0x1ff) as usize;
    let pd_index = ((virtual_address >> 21) & 0x1ff) as usize;
    let pt_index = ((virtual_address >> 12) & 0x1ff) as usize;

    let pml4e = unsafe { core::ptr::read_volatile(table_entry(pml4, pml4_index)?) };
    if pml4e & PRESENT == 0 {
        return Err("D24-E test remap is missing its PML4 entry");
    }
    let pdpte = unsafe { core::ptr::read_volatile(table_entry(pml4e & ADDRESS_MASK, pdpt_index)?) };
    if pdpte & PRESENT == 0 || pdpte & HUGE_PAGE != 0 {
        return Err("D24-E test remap has an invalid PDPT entry");
    }
    let pde = unsafe { core::ptr::read_volatile(table_entry(pdpte & ADDRESS_MASK, pd_index)?) };
    if pde & PRESENT == 0 || pde & HUGE_PAGE != 0 {
        return Err("D24-E test remap has an invalid page-directory entry");
    }
    let pte_pointer = table_entry(pde & ADDRESS_MASK, pt_index)?;
    let pte = unsafe { core::ptr::read_volatile(pte_pointer) };
    if pte & PRESENT == 0 || pte & ADDRESS_MASK != expected_physical || pte & USER != 0 {
        return Err("D24-E test remap did not find the expected supervisor mapping");
    }

    unsafe {
        core::ptr::write_volatile(pte_pointer, (pte & !ADDRESS_MASK) | replacement_physical);
        core::arch::asm!(
            "invlpg [{}]",
            in(reg) virtual_address,
            options(nostack, preserves_flags)
        );
    }
    Ok(())
}

/// Install a normal supervisor-only 4 KiB mapping.
pub fn map_4k(
    virtual_address: u64,
    physical_address: u64,
    flags: PageFlags,
) -> Result<(), &'static str> {
    map_4k_with_attributes(virtual_address, physical_address, flags, 0)
}

/// Install a writable, supervisor-only, non-executable MMIO mapping.
///
/// The leaf PTE selects PAT index 3, configured as uncacheable (UC).
/// The caller must reserve the virtual address and ensure there is no
/// conflicting cacheable alias of this physical device-memory range.
pub fn map_mmio_4k(virtual_address: u64, physical_address: u64) -> Result<(), &'static str> {
    if !is_canonical(virtual_address) {
        return Err("Non-canonical MMIO virtual address");
    }

    if virtual_address & (PAGE_SIZE - 1) != 0 || physical_address & (PAGE_SIZE - 1) != 0 {
        return Err("MMIO addresses must be page aligned");
    }

    if physical_address & !ADDRESS_MASK != 0 {
        return Err("MMIO physical address exceeds supported width");
    }

    if memory::range_overlaps_usable_ram(physical_address, PAGE_SIZE) {
        return Err("MMIO page overlaps usable physical RAM");
    }

    if paging::inspect(virtual_address).is_some() {
        return Err("MMIO virtual address is already mapped");
    }

    remove_hhdm_alias(physical_address)?;

    map_4k_with_attributes(
        virtual_address,
        physical_address,
        PageFlags {
            writable: true,
            executable: false,
        },
        MMIO_CACHE_ATTRIBUTES,
    )
}

/// Calculate the page-aligned physical span for an MMIO range.
fn mmio_page_span(physical_address: u64, length: u64) -> Result<(u64, u64, u64), &'static str> {
    if length == 0 {
        return Err("MMIO range cannot be empty");
    }

    let byte_end = physical_address
        .checked_add(length)
        .ok_or("MMIO physical range overflow")?;

    let page_start = physical_address & !(PAGE_SIZE - 1);

    let page_end = byte_end
        .checked_add(PAGE_SIZE - 1)
        .ok_or("MMIO page alignment overflow")?
        & !(PAGE_SIZE - 1);

    let mapped_length = page_end
        .checked_sub(page_start)
        .ok_or("Invalid MMIO page span")?;

    if mapped_length == 0 || mapped_length / PAGE_SIZE > 4096 {
        return Err("MMIO range exceeds mapping limit");
    }

    if (page_end - PAGE_SIZE) & !ADDRESS_MASK != 0 {
        return Err("MMIO range exceeds supported physical address width");
    }

    Ok((page_start, mapped_length, physical_address - page_start))
}

/// Map a physical MMIO range into a caller-reserved virtual range.
///
/// `virtual_base` must be page-aligned and correspond to the aligned
/// physical page containing `physical_address`.
///
/// Returns the virtual address corresponding to the original physical
/// address, including its initial page offset.
pub fn map_mmio_range(
    virtual_base: u64,
    physical_address: u64,
    length: u64,
) -> Result<u64, &'static str> {
    if virtual_base & (PAGE_SIZE - 1) != 0 {
        return Err("MMIO virtual base is not page aligned");
    }

    let (physical_page, mapped_length, initial_offset) = mmio_page_span(physical_address, length)?;

    let virtual_end = virtual_base
        .checked_add(mapped_length - 1)
        .ok_or("MMIO virtual range overflow")?;

    if !is_canonical(virtual_base)
        || !is_canonical(virtual_end)
        || ((virtual_base >> 47) & 1) != ((virtual_end >> 47) & 1)
    {
        return Err("MMIO virtual range is not canonical");
    }

    // Preflight the complete range before changing any mappings.
    let mut offset = 0u64;

    while offset < mapped_length {
        let physical_page_address = physical_page + offset;
        let virtual_page_address = virtual_base + offset;

        if memory::range_overlaps_usable_ram(physical_page_address, PAGE_SIZE) {
            return Err("MMIO range overlaps usable physical RAM");
        }

        if paging::inspect(virtual_page_address).is_some() {
            return Err("MMIO virtual range contains an existing mapping");
        }

        offset += PAGE_SIZE;
    }

    // Install mappings. Roll back completed pages if a later page fails.
    let mut mapped = 0u64;

    while mapped < mapped_length {
        match map_mmio_4k(virtual_base + mapped, physical_page + mapped) {
            Ok(()) => mapped += PAGE_SIZE,
            Err(error) => {
                while mapped != 0 {
                    mapped -= PAGE_SIZE;
                    let _ = unmap_mmio_4k(virtual_base + mapped);
                }

                return Err(error);
            }
        }
    }

    virtual_base
        .checked_add(initial_offset)
        .ok_or("MMIO returned virtual address overflow")
}

/// Unmap a previously mapped physical MMIO range.
///
/// `virtual_base` is the page-aligned base originally passed to
/// map_mmio_range. Device memory is never freed.
pub fn unmap_mmio_range(
    virtual_base: u64,
    physical_address: u64,
    length: u64,
) -> Result<(), &'static str> {
    if virtual_base & (PAGE_SIZE - 1) != 0 {
        return Err("MMIO virtual base is not page aligned");
    }

    let (_, mapped_length, _) = mmio_page_span(physical_address, length)?;

    let virtual_end = virtual_base
        .checked_add(mapped_length - 1)
        .ok_or("MMIO virtual range overflow")?;

    if !is_canonical(virtual_base)
        || !is_canonical(virtual_end)
        || ((virtual_base >> 47) & 1) != ((virtual_end >> 47) & 1)
    {
        return Err("MMIO virtual range is not canonical");
    }

    let mut offset = 0u64;

    while offset < mapped_length {
        unmap_mmio_4k(virtual_base + offset)?;
        offset += PAGE_SIZE;
    }

    Ok(())
}

/// Change permissions on an existing supervisor-only 4 KiB mapping.
///
/// The physical frame and unrelated PTE attributes are preserved.
/// Huge-page mappings and user mappings are deliberately rejected.
pub fn protect_4k(virtual_address: u64, flags: PageFlags) -> Result<(), &'static str> {
    if !is_canonical(virtual_address) {
        return Err("Non-canonical virtual address");
    }

    if virtual_address & (PAGE_SIZE - 1) != 0 {
        return Err("Virtual address is not page aligned");
    }

    let cr4: u64;
    let cr3: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr4",
            out(reg) cr4,
            options(nomem, nostack, preserves_flags)
        );
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    if cr4 & (1 << 12) != 0 {
        return Err("Five-level paging is not supported");
    }

    let pml4_physical = cr3 & ADDRESS_MASK;
    if pml4_physical == 0 {
        return Err("Invalid active PML4 address");
    }

    let pml4_index = ((virtual_address >> 39) & 0x1ff) as usize;
    let pdpt_index = ((virtual_address >> 30) & 0x1ff) as usize;
    let pd_index = ((virtual_address >> 21) & 0x1ff) as usize;
    let pt_index = ((virtual_address >> 12) & 0x1ff) as usize;

    let pml4e = unsafe { core::ptr::read_volatile(table_entry(pml4_physical, pml4_index)?) };
    if pml4e & PRESENT == 0 || pml4e & USER != 0 {
        return Err("Missing or user-accessible PML4 entry");
    }

    let pdpte = unsafe { core::ptr::read_volatile(table_entry(pml4e & ADDRESS_MASK, pdpt_index)?) };
    if pdpte & PRESENT == 0 || pdpte & USER != 0 {
        return Err("Missing or user-accessible PDPT entry");
    }
    if pdpte & HUGE_PAGE != 0 {
        return Err("1 GiB mappings cannot be changed with protect_4k");
    }

    let pde = unsafe { core::ptr::read_volatile(table_entry(pdpte & ADDRESS_MASK, pd_index)?) };
    if pde & PRESENT == 0 || pde & USER != 0 {
        return Err("Missing or user-accessible page-directory entry");
    }
    if pde & HUGE_PAGE != 0 {
        return Err("2 MiB mappings cannot be changed with protect_4k");
    }

    let pte_pointer = table_entry(pde & ADDRESS_MASK, pt_index)?;
    let mut pte = unsafe { core::ptr::read_volatile(pte_pointer) };

    if pte & PRESENT == 0 {
        return Err("Virtual address is not mapped");
    }
    if pte & USER != 0 {
        return Err("User mappings are not supported");
    }

    if flags.writable {
        pte |= WRITABLE;
    } else {
        pte &= !WRITABLE;
    }

    if flags.executable {
        pte &= !NX;
    } else {
        pte |= NX;
    }

    unsafe {
        core::ptr::write_volatile(pte_pointer, pte);

        // INVLPG invalidates this address, including a global translation.
        core::arch::asm!(
            "invlpg [{}]",
            in(reg) virtual_address,
            options(nostack, preserves_flags)
        );
    }

    crate::smp::remote_tlb_shootdown(virtual_address)?;

    let mapping =
        paging::inspect(virtual_address).ok_or("Mapping disappeared after permission update")?;

    if mapping.page_size != PAGE_SIZE
        || mapping.writable != flags.writable
        || mapping.executable != flags.executable
        || mapping.user
    {
        return Err("Updated page permissions failed verification");
    }

    Ok(())
}

/// Report the runtime virtual-to-physical mapping for a kernel section boundary.
fn report_kernel_mapping(name: &str, virtual_address: u64) -> Result<(), &'static str> {
    let mapping =
        paging::inspect(virtual_address).ok_or("Kernel section boundary is not mapped")?;

    kprintln!(
        "[VM] {}: VA={:#018x}, PA={:#018x}, page={} bytes, writable={}, executable={}",
        name,
        virtual_address,
        mapping.physical_address,
        mapping.page_size,
        mapping.writable,
        mapping.executable
    );

    Ok(())
}

/// Remove an existing supervisor-only 4 KiB virtual mapping.
///
/// Returns the physical frame address. The frame is not freed, and
/// intermediate page tables are not reclaimed.
fn unmap_4k_with_attributes(
    virtual_address: u64,
    expected_cache_attributes: Option<u64>,
) -> Result<u64, &'static str> {
    if !is_canonical(virtual_address) {
        return Err("Non-canonical virtual address");
    }

    if virtual_address & (PAGE_SIZE - 1) != 0 {
        return Err("Virtual address is not page aligned");
    }

    let cr4: u64;
    let cr3: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr4",
            out(reg) cr4,
            options(nomem, nostack, preserves_flags)
        );
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    if cr4 & (1 << 12) != 0 {
        return Err("Five-level paging is not supported");
    }

    let pml4_physical = cr3 & ADDRESS_MASK;
    if pml4_physical == 0 {
        return Err("Invalid active PML4 address");
    }

    let pml4_index = ((virtual_address >> 39) & 0x1ff) as usize;
    let pdpt_index = ((virtual_address >> 30) & 0x1ff) as usize;
    let pd_index = ((virtual_address >> 21) & 0x1ff) as usize;
    let pt_index = ((virtual_address >> 12) & 0x1ff) as usize;

    let pml4e = unsafe { core::ptr::read_volatile(table_entry(pml4_physical, pml4_index)?) };

    if pml4e & PRESENT == 0 {
        return Err("Missing PML4 entry");
    }

    let pdpte = unsafe { core::ptr::read_volatile(table_entry(pml4e & ADDRESS_MASK, pdpt_index)?) };

    if pdpte & PRESENT == 0 {
        return Err("Missing PDPT entry");
    }

    if pdpte & HUGE_PAGE != 0 {
        return Err("1 GiB mappings cannot be removed with unmap_4k");
    }

    let pde = unsafe { core::ptr::read_volatile(table_entry(pdpte & ADDRESS_MASK, pd_index)?) };

    if pde & PRESENT == 0 {
        return Err("Missing page-directory entry");
    }

    if pde & HUGE_PAGE != 0 {
        return Err("2 MiB mappings cannot be removed with unmap_4k");
    }

    let pte_pointer = table_entry(pde & ADDRESS_MASK, pt_index)?;
    let pte = unsafe { core::ptr::read_volatile(pte_pointer) };

    if pte & PRESENT == 0 {
        return Err("Virtual address is not mapped");
    }

    // x86 user accessibility is the AND of U/S across all paging levels.
    // Reject an effectively user-accessible mapping, not an isolated U/S bit
    // below a supervisor-only PML4 entry (a valid bootloader HHDM layout).
    if (pml4e & USER != 0) && (pdpte & USER != 0) && (pde & USER != 0) && (pte & USER != 0) {
        return Err("Effectively user-accessible mappings cannot be unmapped here");
    }

    if let Some(expected) = expected_cache_attributes {
        let actual = pte & (PAGE_WRITE_THROUGH | PAGE_CACHE_DISABLE | PTE_PAT);

        if actual != expected {
            return Err("Mapping does not have the expected MMIO cache attributes");
        }

        if pte & (WRITABLE | NX) != (WRITABLE | NX) {
            return Err("MMIO mapping permissions are not writable and non-executable");
        }
    }

    let physical_address = pte & ADDRESS_MASK;

    // Clear the complete leaf entry, then invalidate its cached translation.
    unsafe {
        core::ptr::write_volatile(pte_pointer, 0);

        core::arch::asm!(
            "invlpg [{}]",
            in(reg) virtual_address,
            options(nostack, preserves_flags)
        );
    }

    crate::smp::remote_tlb_shootdown(virtual_address)?;

    if paging::inspect(virtual_address).is_some() {
        return Err("Mapping remains present after unmap");
    }

    Ok(physical_address)
}

/// Remove a normal supervisor-only 4 KiB mapping.
pub fn unmap_4k(virtual_address: u64) -> Result<u64, &'static str> {
    unmap_4k_with_attributes(virtual_address, None)
}

/// Remove an MMIO mapping after verifying its UC cache attributes.
///
/// Returns the physical page address. It never frees device memory.
pub fn unmap_mmio_4k(virtual_address: u64) -> Result<u64, &'static str> {
    unmap_4k_with_attributes(virtual_address, Some(MMIO_CACHE_ATTRIBUTES))
}

fn report_kernel_sections() -> Result<(), &'static str> {
    let text_start = core::ptr::addr_of!(__text_start) as u64;
    let text_end = core::ptr::addr_of!(__text_end) as u64;
    let rodata_start = core::ptr::addr_of!(__rodata_start) as u64;
    let rodata_end = core::ptr::addr_of!(__rodata_end) as u64;
    let data_start = core::ptr::addr_of!(__data_start) as u64;
    let data_end = core::ptr::addr_of!(__data_end) as u64;
    let bss_start = core::ptr::addr_of!(__bss_start) as u64;
    let bss_end = core::ptr::addr_of!(__bss_end) as u64;

    if text_end <= text_start
        || rodata_end <= rodata_start
        || data_end <= data_start
        || bss_end <= bss_start
    {
        return Err("Invalid kernel section boundaries");
    }

    kprintln!("========== KERNEL SECTION MAPPINGS ==========");

    report_kernel_mapping(".text start", text_start)?;
    report_kernel_mapping(".text last byte", text_end - 1)?;
    report_kernel_mapping(".rodata start", rodata_start)?;
    report_kernel_mapping(".rodata last byte", rodata_end - 1)?;
    report_kernel_mapping(".data start", data_start)?;
    report_kernel_mapping(".data last byte", data_end - 1)?;
    report_kernel_mapping(".bss start", bss_start)?;
    report_kernel_mapping(".bss last byte", bss_end - 1)?;

    Ok(())
}

const PAGE_ACCESSED: u64 = 1 << 5;
const PAGE_DIRTY: u64 = 1 << 6;
const PAGE_GLOBAL: u64 = 1 << 8;
const PAGE_PAT_LARGE: u64 = 1 << 12;
const PAGE_2M_SIZE: u64 = 2 * 1024 * 1024;
const PAGE_1G_SIZE: u64 = 1024 * 1024 * 1024;

/// Flush all cached translations, including global translations.
fn flush_all_tlb() {
    let cr4: u64;
    let cr3: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr4",
            out(reg) cr4,
            options(nomem, nostack, preserves_flags)
        );
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    if cr4 & (1 << 7) != 0 {
        unsafe {
            core::arch::asm!(
                "mov cr4, {}",
                in(reg) (cr4 & !(1 << 7)),
                options(nostack, preserves_flags)
            );
            core::arch::asm!(
                "mov cr4, {}",
                in(reg) cr4,
                options(nostack, preserves_flags)
            );
        }
    } else {
        unsafe {
            core::arch::asm!(
                "mov cr3, {}",
                in(reg) cr3,
                options(nostack, preserves_flags)
            );
        }
    }
}

/// Replace one 1 GiB HHDM leaf mapping with an equivalent 512-entry PD.
///
/// Limine may use 1 GiB PDPTE leaves for the direct map. Before changing a
/// single 4 KiB alias, demote that leaf into 512 equivalent 2 MiB PDE leaves.
/// Large-page PAT remains in bit 12; cache, permission, accessed/dirty,
/// global, software and NX attributes are preserved on every child leaf.
fn split_hhdm_1g(physical_address: u64) -> Result<(), &'static str> {
    let hhdm_base = hhdm::offset().ok_or("HHDM offset unavailable")?;
    let physical_base = physical_address & !(PAGE_1G_SIZE - 1);
    let virtual_address = hhdm_base
        .checked_add(physical_base)
        .ok_or("HHDM address overflow")?;

    let cr3: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    let pml4_physical = cr3 & ADDRESS_MASK;
    let pml4_index = ((virtual_address >> 39) & 0x1ff) as usize;
    let pdpt_index = ((virtual_address >> 30) & 0x1ff) as usize;
    let pml4e = unsafe { core::ptr::read_volatile(table_entry(pml4_physical, pml4_index)?) };
    if pml4e & PRESENT == 0 || pml4e & HUGE_PAGE != 0 {
        return Err("HHDM PML4 entry is missing or invalid");
    }

    let pdpte_pointer = table_entry(pml4e & ADDRESS_MASK, pdpt_index)?;
    let pdpte = unsafe { core::ptr::read_volatile(pdpte_pointer) };
    if pdpte & PRESENT == 0 {
        return Err("HHDM PDPT entry missing");
    }

    if pdpte & HUGE_PAGE == 0 {
        let mapping = paging::inspect(virtual_address)
            .ok_or("HHDM mapping missing while checking 1 GiB split")?;
        if mapping.page_size <= PAGE_2M_SIZE {
            return Ok(());
        }
        return Err("HHDM mapping is not a supported 1 GiB, 2 MiB or 4 KiB page");
    }

    let mapped_base = pdpte & 0x000f_ffff_c000_0000;
    if mapped_base != physical_base {
        return Err("HHDM 1 GiB physical base mismatch");
    }

    let pd_physical = allocate_zeroed_frame()?;
    let leaf_flags = pdpte
        & (PRESENT
            | WRITABLE
            | USER
            | PAGE_WRITE_THROUGH
            | PAGE_CACHE_DISABLE
            | PAGE_ACCESSED
            | PAGE_DIRTY
            | HUGE_PAGE
            | PAGE_GLOBAL
            | (7 << 9)
            | PAGE_PAT_LARGE
            | NX);

    for index in 0..512usize {
        let child_physical = mapped_base + (index as u64 * PAGE_2M_SIZE);
        let entry_pointer = table_entry(pd_physical, index)?;
        unsafe {
            core::ptr::write_volatile(entry_pointer, child_physical | leaf_flags);
        }
    }

    // The former leaf is now a pointer to a page directory. Keep effective
    // user and execute permissions; make the table writable so each child
    // PDE can express the original leaf's write permission independently.
    let table_flags = PRESENT | WRITABLE | (pdpte & (USER | PAGE_ACCESSED | NX));
    unsafe {
        core::ptr::write_volatile(pdpte_pointer, pd_physical | table_flags);
    }
    flush_all_tlb();

    let check = paging::inspect(virtual_address).ok_or("HHDM mapping missing after 1 GiB split")?;
    if check.page_size != PAGE_2M_SIZE || check.physical_address != physical_base {
        return Err("HHDM 1 GiB split verification failed");
    }

    kprintln!(
        "[VM] Demoted HHDM 1 GiB leaf at PA={:#018x} into 512 equivalent 2 MiB leaves.",
        physical_base
    );
    Ok(())
}

/// Replace one 2 MiB HHDM leaf mapping with an equivalent 512-entry PT.
/// A containing 1 GiB PDPTE leaf is demoted first when present.
fn split_hhdm_2m(physical_address: u64) -> Result<(), &'static str> {
    split_hhdm_1g(physical_address)?;
    let hhdm_base = hhdm::offset().ok_or("HHDM offset unavailable")?;

    let physical_base = physical_address & !(PAGE_2M_SIZE - 1);
    let virtual_address = hhdm_base
        .checked_add(physical_base)
        .ok_or("HHDM address overflow")?;

    let cr3: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    let pml4_physical = cr3 & ADDRESS_MASK;
    let pml4_index = ((virtual_address >> 39) & 0x1ff) as usize;
    let pdpt_index = ((virtual_address >> 30) & 0x1ff) as usize;
    let pd_index = ((virtual_address >> 21) & 0x1ff) as usize;

    let pml4e = unsafe { core::ptr::read_volatile(table_entry(pml4_physical, pml4_index)?) };
    if pml4e & PRESENT == 0 {
        return Err("HHDM PML4 entry missing");
    }

    let pdpte = unsafe { core::ptr::read_volatile(table_entry(pml4e & ADDRESS_MASK, pdpt_index)?) };
    if pdpte & PRESENT == 0 || pdpte & HUGE_PAGE != 0 {
        return Err("HHDM PDPT entry missing or unexpectedly huge");
    }

    let pde_pointer = table_entry(pdpte & ADDRESS_MASK, pd_index)?;

    let pde = unsafe { core::ptr::read_volatile(pde_pointer) };

    if pde & PRESENT == 0 {
        return Err("HHDM page-directory entry missing");
    }

    if pde & HUGE_PAGE == 0 {
        let existing = paging::inspect(virtual_address)
            .ok_or("HHDM mapping missing after page-table split")?;

        if existing.page_size == PAGE_SIZE && existing.physical_address == physical_base {
            return Ok(());
        }

        if existing.page_size == PAGE_SIZE {
            return Err("Existing HHDM 4 KiB mapping has unexpected physical base");
        }

        return Err("HHDM mapping is not a supported 2 MiB or 4 KiB page");
    }

    let mapped_base = pde & 0x000f_ffff_ffe0_0000;
    if mapped_base != physical_base {
        return Err("HHDM huge-page physical base mismatch");
    }

    let pt_physical = allocate_zeroed_frame()?;

    // Preserve the original large-page leaf attributes.
    // Large-page PAT bit 12 becomes 4 KiB PTE PAT bit 7.
    let mut leaf_flags = pde
        & (PRESENT
        | WRITABLE
        | USER
        | (1 << 3)  // PWT
        | (1 << 4)  // PCD
        | PAGE_ACCESSED
        | PAGE_DIRTY
        | PAGE_GLOBAL
        | (7 << 9)  // software-available bits
        | NX);

    if pde & PAGE_PAT_LARGE != 0 {
        leaf_flags |= HUGE_PAGE;
    }

    for index in 0..512usize {
        let page_physical = mapped_base + (index as u64 * PAGE_SIZE);
        let entry_pointer = table_entry(pt_physical, index)?;

        unsafe {
            core::ptr::write_volatile(entry_pointer, page_physical | leaf_flags);
        }
    }

    // The replacement PDE points to a page table, not a huge page.
    // The old large-page cache attributes have been transferred to PTEs.
    let mut table_flags = PRESENT | WRITABLE;
    table_flags |= pde & (USER | PAGE_ACCESSED | NX);

    unsafe {
        core::ptr::write_volatile(pde_pointer, pt_physical | table_flags);
    }

    flush_all_tlb();
    crate::smp::remote_tlb_shootdown(virtual_address)?;

    let check =
        paging::inspect(virtual_address).ok_or("HHDM mapping missing after huge-page split")?;

    if check.page_size != PAGE_SIZE || check.physical_address != physical_base {
        return Err("HHDM 4 KiB split verification failed");
    }

    Ok(())
}

/// Remove an existing HHDM alias before mapping a device page as UC.
///
/// A 1 GiB leaf is demoted to 2 MiB leaves, then the target 2 MiB leaf is
/// demoted to 4 KiB PTEs before the exact device alias is removed.
fn remove_hhdm_alias(physical_address: u64) -> Result<(), &'static str> {
    if physical_address & (PAGE_SIZE - 1) != 0 {
        return Err("Physical MMIO page is not aligned");
    }

    let hhdm_base = hhdm::offset().ok_or("HHDM offset unavailable")?;
    let alias = hhdm_base
        .checked_add(physical_address)
        .ok_or("HHDM alias address overflow")?;

    let existing = match paging::inspect(alias) {
        Some(mapping) => mapping,
        None => return Ok(()),
    };

    if existing.page_size == PAGE_1G_SIZE || existing.page_size == PAGE_2M_SIZE {
        split_hhdm_2m(physical_address)?;
    } else if existing.page_size != PAGE_SIZE {
        return Err("Unsupported HHDM mapping size for MMIO page");
    }

    let mapping = paging::inspect(alias).ok_or("HHDM alias disappeared during MMIO preparation")?;

    if mapping.page_size != PAGE_SIZE || mapping.physical_address != physical_address {
        return Err("HHDM alias does not map the expected physical page");
    }

    // Removes only the virtual alias. Never frees the physical device page.
    unmap_4k(alias)?;

    Ok(())
}

/// Clear the writable bit on one physical page's HHDM alias.
fn protect_hhdm_alias(physical_address: u64) -> Result<(), &'static str> {
    if physical_address & (PAGE_SIZE - 1) != 0 {
        return Err("Kernel physical page is not 4 KiB aligned");
    }

    let hhdm_base = hhdm::offset().ok_or("HHDM offset unavailable")?;

    let alias = hhdm_base
        .checked_add(physical_address)
        .ok_or("HHDM alias address overflow")?;

    let cr3: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    let pml4_index = ((alias >> 39) & 0x1ff) as usize;
    let pdpt_index = ((alias >> 30) & 0x1ff) as usize;
    let pd_index = ((alias >> 21) & 0x1ff) as usize;
    let pt_index = ((alias >> 12) & 0x1ff) as usize;

    let pml4e = unsafe { core::ptr::read_volatile(table_entry(cr3 & ADDRESS_MASK, pml4_index)?) };

    let pdpte = unsafe { core::ptr::read_volatile(table_entry(pml4e & ADDRESS_MASK, pdpt_index)?) };

    let pde = unsafe { core::ptr::read_volatile(table_entry(pdpte & ADDRESS_MASK, pd_index)?) };

    if pde & PRESENT == 0 || pde & HUGE_PAGE != 0 {
        return Err("HHDM 4 KiB page table is not installed");
    }

    let pte_pointer = table_entry(pde & ADDRESS_MASK, pt_index)?;
    let pte = unsafe { core::ptr::read_volatile(pte_pointer) };

    if pte & PRESENT == 0 || pte & ADDRESS_MASK != physical_address {
        return Err("HHDM alias does not map the expected physical page");
    }

    // Keep kernel text and rodata aliases non-executable even while
    // global HHDM NX is deferred for the Limine AP bootstrap.
    unsafe {
        core::ptr::write_volatile(pte_pointer, (pte & !WRITABLE) | NX);
    }

    Ok(())
}

/// Protect every page occupied by a kernel section through its HHDM alias.
fn protect_kernel_section_aliases(
    name: &str,
    start: u64,
    end: u64,
    expected_executable: bool,
) -> Result<(), &'static str> {
    if end <= start {
        return Err("Invalid kernel section range");
    }

    let mut virtual_page = start & !(PAGE_SIZE - 1);
    let hhdm_base = hhdm::offset().ok_or("HHDM offset unavailable")?;

    while virtual_page < end {
        let kernel_mapping =
            paging::inspect(virtual_page).ok_or("Kernel section page is not mapped")?;

        if kernel_mapping.page_size != PAGE_SIZE
            || kernel_mapping.writable
            || kernel_mapping.executable != expected_executable
        {
            return Err("Unexpected original kernel section permissions");
        }

        let physical_page = kernel_mapping.physical_address & !(PAGE_SIZE - 1);

        split_hhdm_2m(physical_page)?;
        protect_hhdm_alias(physical_page)?;

        let alias = hhdm_base
            .checked_add(physical_page)
            .ok_or("HHDM alias address overflow")?;

        let alias_mapping = paging::inspect(alias).ok_or("Protected HHDM alias is not mapped")?;

        if alias_mapping.page_size != PAGE_SIZE
            || alias_mapping.physical_address != physical_page
            || alias_mapping.writable
            || alias_mapping.executable
        {
            return Err("HHDM kernel alias protection verification failed");
        }

        kprintln!("[VM] {} alias protected: PA={:#018x}", name, physical_page);

        virtual_page += PAGE_SIZE;
    }

    Ok(())
}

/// Protect kernel text and read-only data aliases without changing data/BSS.
fn protect_kernel_hhdm_aliases() -> Result<(), &'static str> {
    let text_start = core::ptr::addr_of!(__text_start) as u64;
    let text_end = core::ptr::addr_of!(__text_end) as u64;
    let rodata_start = core::ptr::addr_of!(__rodata_start) as u64;
    let rodata_end = core::ptr::addr_of!(__rodata_end) as u64;
    let data_start = core::ptr::addr_of!(__data_start) as u64;
    let bss_start = core::ptr::addr_of!(__bss_start) as u64;

    protect_kernel_section_aliases(".text", text_start, text_end, true)?;

    protect_kernel_section_aliases(".rodata", rodata_start, rodata_end, false)?;

    flush_all_tlb();

    // Writable data and BSS must remain writable through their HHDM aliases.
    for (name, virtual_address) in [(".data", data_start), (".bss", bss_start)] {
        let kernel_mapping =
            paging::inspect(virtual_address).ok_or("Kernel writable section is not mapped")?;

        let alias = hhdm_base_for_check(kernel_mapping.physical_address)?;

        let alias_mapping =
            paging::inspect(alias).ok_or("Writable section HHDM alias is missing")?;

        // Global HHDM NX is committed after the AP handoff.
        if !kernel_mapping.writable || !alias_mapping.writable {
            return Err("Writable data/BSS HHDM permissions changed unexpectedly");
        }

        kprintln!(
            "[VM] {} HHDM alias remains writable; global NX is deferred.",
            name
        );
    }

    Ok(())
}

fn hhdm_base_for_check(physical_address: u64) -> Result<u64, &'static str> {
    hhdm::offset()
        .ok_or("HHDM offset unavailable")?
        .checked_add(physical_address)
        .ok_or("HHDM alias address overflow")
}

fn test_kernel_address_space() {
    kprintln!("");
    kprintln!("========== AERA ADDRESS SPACE TEST ==========");

    let mut new_space = match crate::address_space::AddressSpace::create_kernel() {
        Ok(space) => space,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: Creation failed: {}", error);
            return;
        }
    };
    let new_root = new_space.root_physical();

    let active_cr3: u64;
    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) active_cr3,
            options(nomem, nostack, preserves_flags)
        );
    }
    let active_root = active_cr3 & ADDRESS_MASK;

    if new_root == active_root {
        kprintln!("[ASPACE] FAIL: New root equals active root.");
        return;
    }

    kprintln!("[ASPACE] New PML4: {:#018x}", new_root);

    let text_virtual = core::ptr::addr_of!(__text_start) as u64;

    let active_text = match paging::inspect(text_virtual) {
        Some(mapping) => mapping,
        None => {
            kprintln!("[ASPACE] FAIL: Active kernel text mapping missing.");
            return;
        }
    };

    let new_text = match paging::inspect_root(new_root, text_virtual) {
        Some(mapping) => mapping,
        None => {
            kprintln!("[ASPACE] FAIL: Kernel text missing from new root.");
            return;
        }
    };

    if active_text.physical_address != new_text.physical_address
        || active_text.page_size != new_text.page_size
        || active_text.writable != new_text.writable
        || active_text.user != new_text.user
        || active_text.executable != new_text.executable
        || new_text.writable
        || new_text.user
        || !new_text.executable
    {
        kprintln!("[ASPACE] FAIL: Kernel text mapping mismatch.");
        return;
    }

    kprintln!("[ASPACE] Kernel text mapping verified.");

    let hhdm_base = match hhdm::offset() {
        Some(offset) => offset,
        None => {
            kprintln!("[ASPACE] FAIL: HHDM unavailable.");
            return;
        }
    };

    let hhdm_text = match hhdm_base.checked_add(active_text.physical_address) {
        Some(address) => address,
        None => {
            kprintln!("[ASPACE] FAIL: HHDM address overflow.");
            return;
        }
    };

    let active_alias = match paging::inspect(hhdm_text) {
        Some(mapping) => mapping,
        None => {
            kprintln!("[ASPACE] FAIL: Active HHDM text alias missing.");
            return;
        }
    };

    let new_alias = match paging::inspect_root(new_root, hhdm_text) {
        Some(mapping) => mapping,
        None => {
            kprintln!("[ASPACE] FAIL: HHDM missing from new root.");
            return;
        }
    };

    if active_alias.physical_address != new_alias.physical_address
        || active_alias.page_size != new_alias.page_size
        || active_alias.writable != new_alias.writable
        || active_alias.user != new_alias.user
        || active_alias.executable != new_alias.executable
        || new_alias.writable
        || new_alias.user
        || new_alias.executable
    {
        kprintln!("[ASPACE] FAIL: HHDM permissions or mapping mismatch.");
        return;
    }

    kprintln!("[ASPACE] HHDM text alias verified (RO/NX).");

    if paging::inspect_root(new_root, 0x0040_0000).is_some() {
        kprintln!("[ASPACE] FAIL: Lower-half user mapping unexpectedly present.");
        return;
    }

    let user_va = 0x0040_0000;

    let frames_before_wx_test = new_space.owned_frame_count();
    let wx_result = new_space.map_zeroed_user_page(
        0x0080_0000,
        crate::address_space::UserPageFlags {
            writable: true,
            executable: true,
        },
    );

    if wx_result.is_ok() || new_space.owned_frame_count() != frames_before_wx_test {
        kprintln!("[ASPACE] FAIL: W^X violation was not rejected safely.");
        return;
    }

    kprintln!("[ASPACE] W^X policy enforced; no frames allocated.");

    // Preserve any pre-existing identity/bootloader mapping in the
    // active root; isolation means our new mapping must not alter it.
    let active_mapping_before = paging::inspect_root(active_root, user_va);

    let user_frame = match new_space.map_zeroed_user_page(
        user_va,
        crate::address_space::UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: User mapping failed: {}", error);
            return;
        }
    };

    let user_mapping = match paging::inspect_root(new_root, user_va) {
        Some(mapping) => mapping,
        None => {
            kprintln!("[ASPACE] FAIL: User mapping not present.");
            return;
        }
    };

    if user_mapping.physical_address != user_frame
        || !user_mapping.user
        || !user_mapping.writable
        || user_mapping.executable
    {
        kprintln!("[ASPACE] FAIL: User mapping permissions incorrect.");
        return;
    }

    let active_mapping_after = paging::inspect_root(active_root, user_va);

    let active_mapping_unchanged = match (active_mapping_before, active_mapping_after) {
        (None, None) => true,
        (Some(before), Some(after)) => {
            before.physical_address == after.physical_address
                && before.page_size == after.page_size
                && before.writable == after.writable
                && before.user == after.user
                && before.executable == after.executable
        }
        _ => false,
    };

    let user_mapping_isolated = match active_mapping_after {
        Some(mapping) => mapping.physical_address != user_frame && !mapping.user,
        None => true,
    };

    if !active_mapping_unchanged || !user_mapping_isolated {
        kprintln!("[ASPACE] FAIL: Active kernel mapping changed or user page leaked.");
        return;
    }

    kprintln!("[ASPACE] Private user page mapped at {:#x}.", user_va);
    kprintln!("[ASPACE] User frame: {:#018x}", user_frame);
    kprintln!("[ASPACE] User permissions verified: RW/NX.");

    // Complete the user-page permission matrix.
    for (va, writable, executable) in [
        (0x0040_1000, false, false), // RO/NX
        (0x0040_2000, false, true),  // RO/X
    ] {
        let frame = match new_space.map_zeroed_user_page(
            va,
            crate::address_space::UserPageFlags {
                writable,
                executable,
            },
        ) {
            Ok(frame) => frame,
            Err(error) => {
                kprintln!("[ASPACE] FAIL: Permission-matrix mapping: {}", error);
                return;
            }
        };

        let mapping = match paging::inspect_root(new_root, va) {
            Some(mapping) => mapping,
            None => {
                kprintln!("[ASPACE] FAIL: Permission-matrix page missing.");
                return;
            }
        };

        if mapping.physical_address != frame
            || !mapping.user
            || mapping.writable != writable
            || mapping.executable != executable
        {
            kprintln!("[ASPACE] FAIL: Permission-matrix permissions incorrect.");
            return;
        }
    }

    kprintln!("[ASPACE] Permission matrix passed: RO/NX, RW/NX, RO/X.");
    kprintln!("[ASPACE] W+X rejected.");

    // Verify unmapping removes the virtual mapping without freeing its frame.
    let frames_before_unmap = new_space.owned_frame_count();

    let unmapped_frame = match new_space.unmap_user_page(0x0040_2000) {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: User unmap failed: {}", error);
            return;
        }
    };

    if paging::inspect_root(new_root, 0x0040_2000).is_some()
        || unmapped_frame == 0
        || new_space.owned_frame_count() != frames_before_unmap
    {
        kprintln!("[ASPACE] FAIL: User unmap or frame-retention check failed.");
        return;
    }

    kprintln!("[ASPACE] User unmap verified; physical frame retained.");

    // Release a privately owned user data frame and verify PMM reuse.
    let release_va = 0x0040_3000;

    let release_frame = match new_space.map_zeroed_user_page(
        release_va,
        crate::address_space::UserPageFlags {
            writable: false,
            executable: false,
        },
    ) {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: Release test mapping: {}", error);
            return;
        }
    };

    let owned_before_release = new_space.owned_frame_count();

    let released = match new_space.release_user_page(release_va) {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: User frame release: {}", error);
            return;
        }
    };

    if released != release_frame
        || paging::inspect_root(new_root, release_va).is_some()
        || new_space.owned_frame_count() + 1 != owned_before_release
    {
        kprintln!("[ASPACE] FAIL: Released frame ownership mismatch.");
        return;
    }

    let reused = match crate::memory::allocate_frame() {
        Some(frame) => frame,
        None => {
            kprintln!("[ASPACE] FAIL: PMM allocation after release failed.");
            return;
        }
    };

    if reused != released {
        let _ = crate::memory::free_frame(reused);
        kprintln!("[ASPACE] FAIL: PMM did not reuse released frame.");
        return;
    }

    if crate::memory::free_frame(reused).is_err() {
        kprintln!("[ASPACE] FAIL: Could not restore reused frame.");
        return;
    }

    kprintln!("[ASPACE] User frame released and reused by PMM.");

    // Exercise reclamation across separate PT, PD and PDPT branches.
    let table_test_base = 0x0000_0080_0000_0000u64;
    let table_test_pages = [
        table_test_base,
        table_test_base + 0x20_0000,   // Different PD entry.
        table_test_base + 0x4000_0000, // Different PDPT entry.
    ];
    let owned_before_table_test = new_space.owned_frame_count();

    for va in table_test_pages {
        if let Err(error) = new_space.map_zeroed_user_page(
            va,
            crate::address_space::UserPageFlags {
                writable: true,
                executable: false,
            },
        ) {
            kprintln!("[ASPACE] FAIL: Table-reclamation mapping: {}", error);
            return;
        }
    }

    // One PDPT, two PDs, three PTs and three data frames.
    if new_space.owned_frame_count() != owned_before_table_test + 9 {
        kprintln!("[ASPACE] FAIL: Unexpected table-test ownership count.");
        return;
    }

    // Removing page A reclaims its PT, but must retain the PD
    // containing page B and the PDPT containing page C.
    if new_space.release_user_page(table_test_pages[0]).is_err()
        || new_space.owned_frame_count() != owned_before_table_test + 7
        || paging::inspect_root(new_root, table_test_pages[0]).is_some()
        || paging::inspect_root(new_root, table_test_pages[1]).is_none()
        || paging::inspect_root(new_root, table_test_pages[2]).is_none()
    {
        kprintln!("[ASPACE] FAIL: Populated PD/PDPT was reclaimed.");
        return;
    }

    kprintln!("[ASPACE] Populated PD and PDPT retention verified.");

    // Removing page B empties its PD, but page C still needs
    // the shared PDPT.
    if new_space.release_user_page(table_test_pages[1]).is_err()
        || new_space.owned_frame_count() != owned_before_table_test + 4
        || paging::inspect_root(new_root, table_test_pages[1]).is_some()
        || paging::inspect_root(new_root, table_test_pages[2]).is_none()
    {
        kprintln!("[ASPACE] FAIL: PDPT was reclaimed while still populated.");
        return;
    }

    kprintln!("[ASPACE] Populated PDPT retention verified.");

    // Removing the final page must reclaim PT, PD and PDPT.
    if new_space.release_user_page(table_test_pages[2]).is_err()
        || new_space.owned_frame_count() != owned_before_table_test
        || table_test_pages
            .iter()
            .any(|va| paging::inspect_root(new_root, *va).is_some())
    {
        kprintln!("[ASPACE] FAIL: Empty page-table hierarchy not reclaimed.");
        return;
    }

    kprintln!("[ASPACE] Empty page-table hierarchy reclaimed (PT/PD/PDPT).");

    kprintln!("[ASPACE] Original root remains isolated.");
    kprintln!(
        "[ASPACE] Address-space-owned frames: {}",
        new_space.owned_frame_count()
    );

    kprintln!("[ASPACE] Lower-half isolation and ownership checks complete.");
    kprintln!("[ASPACE] PASS: Independent PML4 created and verified.");

    test_address_space_switching();

    // Destroy the original test space, including its retained unmapped frame.
    let destroy_root = new_space.root_physical();
    let destroy_count = new_space.owned_frame_count();

    if let Err(error) = new_space.destroy() {
        kprintln!(
            "[ASPACE] FAIL: Destroy retained-frame test space: {}",
            error
        );
        return;
    }

    if new_space.root_physical() != 0 || new_space.owned_frame_count() != 0 {
        kprintln!("[ASPACE] FAIL: Retained-frame test space not invalidated.");
        return;
    }

    let mut recovered = [0u64; 64];

    for index in 0..destroy_count {
        match crate::memory::allocate_frame() {
            Some(frame) => recovered[index] = frame,
            None => {
                let _ = crate::memory::free_frames(&recovered[..index]);
                kprintln!("[ASPACE] FAIL: Retained-frame recovery allocation failed.");
                return;
            }
        }
    }

    let recovered_all = recovered[..destroy_count].contains(&destroy_root)
        && recovered[..destroy_count].contains(&user_frame)
        && recovered[..destroy_count].contains(&unmapped_frame);

    if crate::memory::free_frames(&recovered[..destroy_count]).is_err() || !recovered_all {
        kprintln!("[ASPACE] FAIL: Retained or mapped frame was not reclaimed.");
        return;
    }

    if new_space.destroy().is_ok() {
        kprintln!("[ASPACE] FAIL: Repeated destruction was not rejected.");
        return;
    }

    kprintln!("[ASPACE] Mapped and retained-unmapped frames reclaimed.");
    kprintln!("[ASPACE] Repeated destruction safely rejected.");
    kprintln!("[ASPACE] PASS: Complete address-space reclamation verified.");
}

fn test_address_space_switching() {
    use crate::address_space::{AddressSpace, UserPageFlags};

    kprintln!("");
    kprintln!("========== AERA CR3 SWITCH TEST ==========");

    let mut space_a = match AddressSpace::create_kernel() {
        Ok(space) => space,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: Space A creation: {}", error);
            return;
        }
    };

    let mut space_b = match AddressSpace::create_kernel() {
        Ok(space) => space,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: Space B creation: {}", error);
            return;
        }
    };

    let test_va = 0x0060_0000;
    let flags = UserPageFlags {
        writable: true,
        executable: false,
    };

    let frame_a = match space_a.map_zeroed_user_page(test_va, flags) {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: Space A mapping: {}", error);
            return;
        }
    };

    let frame_b = match space_b.map_zeroed_user_page(test_va, flags) {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[ASPACE] FAIL: Space B mapping: {}", error);
            return;
        }
    };

    if frame_a == frame_b {
        kprintln!("[ASPACE] FAIL: Independent spaces share a data frame.");
        return;
    }

    let value_a = 0xA3EA_0000_0000_0001u64;
    let value_b = 0xA3EA_0000_0000_0002u64;

    let alias_a = match hhdm::phys_to_virt(frame_a) {
        Some(pointer) => pointer.cast::<u64>(),
        None => {
            kprintln!("[ASPACE] FAIL: Space A frame has no HHDM alias.");
            return;
        }
    };

    let alias_b = match hhdm::phys_to_virt(frame_b) {
        Some(pointer) => pointer.cast::<u64>(),
        None => {
            kprintln!("[ASPACE] FAIL: Space B frame has no HHDM alias.");
            return;
        }
    };

    unsafe {
        core::ptr::write_volatile(alias_a, value_a);
        core::ptr::write_volatile(alias_b, value_b);
    }

    // Both spaces map the same VA, but to different physical frames.
    let a_root = space_a.root_physical();
    let b_root = space_b.root_physical();

    let a_mapping = paging::inspect_root(a_root, test_va);
    let b_mapping = paging::inspect_root(b_root, test_va);

    if a_mapping.map(|m| m.physical_address) != Some(frame_a)
        || b_mapping.map(|m| m.physical_address) != Some(frame_b)
    {
        kprintln!("[ASPACE] FAIL: Same-VA mappings are not independent.");
        return;
    }

    // Switch to A, read its private virtual mapping, then always restore
    // the kernel root before doing further logging or work.
    if let Err(error) = space_a.activate() {
        kprintln!("[ASPACE] FAIL: Activate A: {}", error);
        return;
    }

    let observed_a = unsafe { core::ptr::read_volatile(test_va as *const u64) };

    let restore_a = space_a.deactivate();
    if let Err(error) = restore_a {
        kprintln!(
            "[ASPACE] CRITICAL: Could not restore kernel root after A: {}",
            error
        );
        return;
    }

    if observed_a != value_a {
        kprintln!("[ASPACE] FAIL: Space A read {:#018x}", observed_a);
        return;
    }

    kprintln!("[ASPACE] Space A CR3 activation and private read passed.");

    // Repeat with B at exactly the same virtual address.
    if let Err(error) = space_b.activate() {
        kprintln!("[ASPACE] FAIL: Activate B: {}", error);
        return;
    }

    let observed_b = unsafe { core::ptr::read_volatile(test_va as *const u64) };

    let restore_b = space_b.deactivate();
    if let Err(error) = restore_b {
        kprintln!(
            "[ASPACE] CRITICAL: Could not restore kernel root after B: {}",
            error
        );
        return;
    }

    if observed_b != value_b {
        kprintln!("[ASPACE] FAIL: Space B read {:#018x}", observed_b);
        return;
    }

    kprintln!("[ASPACE] Space B CR3 activation and private read passed.");

    // Switch back to A to verify its translation and data survived B.
    if let Err(error) = space_a.activate() {
        kprintln!("[ASPACE] FAIL: Reactivate A: {}", error);
        return;
    }

    let observed_a_again = unsafe { core::ptr::read_volatile(test_va as *const u64) };

    let restore_again = space_a.deactivate();
    if let Err(error) = restore_again {
        kprintln!(
            "[ASPACE] CRITICAL: Could not restore kernel root after A reactivation: {}",
            error
        );
        return;
    }

    if observed_a_again != value_a {
        kprintln!("[ASPACE] FAIL: Space A data changed after switching to B.");
        return;
    }

    kprintln!("[ASPACE] Independent same-VA mappings verified.");
    kprintln!("[ASPACE] Kernel root restored after every switch.");
    kprintln!("[ASPACE] PASS: CR3 address-space switching verified.");

    // Destruction must reject an address space while it is active.
    let a_root = space_a.root_physical();
    let b_root = space_b.root_physical();
    let a_owned = space_a.owned_frame_count();
    let b_owned = space_b.owned_frame_count();

    if let Err(error) = space_a.activate() {
        kprintln!("[ASPACE] FAIL: Activate A for destruction guard: {}", error);
        return;
    }

    let active_destroy_rejected = space_a.destroy().is_err();
    let restore_after_rejection = space_a.deactivate();

    if !active_destroy_rejected
        || restore_after_rejection.is_err()
        || space_a.root_physical() != a_root
        || space_a.owned_frame_count() != a_owned
    {
        kprintln!("[ASPACE] FAIL: Active-space destruction guard failed.");
        return;
    }

    kprintln!("[ASPACE] Active-space destruction safely rejected.");

    // Destroy A, then verify its root and mapped data frame are reusable.
    if let Err(error) = space_a.destroy() {
        kprintln!("[ASPACE] FAIL: Destroy A: {}", error);
        return;
    }

    if space_a.root_physical() != 0 || space_a.owned_frame_count() != 0 {
        kprintln!("[ASPACE] FAIL: Space A was not invalidated after destruction.");
        return;
    }

    let mut recovered_a = [0u64; 64];
    for index in 0..a_owned {
        match crate::memory::allocate_frame() {
            Some(frame) => recovered_a[index] = frame,
            None => {
                let _ = crate::memory::free_frames(&recovered_a[..index]);
                kprintln!("[ASPACE] FAIL: Could not recover Space A frames.");
                return;
            }
        }
    }

    let a_frames_reused =
        recovered_a[..a_owned].contains(&a_root) && recovered_a[..a_owned].contains(&frame_a);

    if crate::memory::free_frames(&recovered_a[..a_owned]).is_err() || !a_frames_reused {
        kprintln!("[ASPACE] FAIL: Space A frames were not fully reusable.");
        return;
    }

    kprintln!("[ASPACE] Space A destroyed; root and data frame reuse verified.");

    // Destroy B independently and verify its root and data frame as well.
    if let Err(error) = space_b.destroy() {
        kprintln!("[ASPACE] FAIL: Destroy B: {}", error);
        return;
    }

    if space_b.root_physical() != 0 || space_b.owned_frame_count() != 0 {
        kprintln!("[ASPACE] FAIL: Space B was not invalidated after destruction.");
        return;
    }

    let mut recovered_b = [0u64; 64];
    for index in 0..b_owned {
        match crate::memory::allocate_frame() {
            Some(frame) => recovered_b[index] = frame,
            None => {
                let _ = crate::memory::free_frames(&recovered_b[..index]);
                kprintln!("[ASPACE] FAIL: Could not recover Space B frames.");
                return;
            }
        }
    }

    let b_frames_reused =
        recovered_b[..b_owned].contains(&b_root) && recovered_b[..b_owned].contains(&frame_b);

    if crate::memory::free_frames(&recovered_b[..b_owned]).is_err() || !b_frames_reused {
        kprintln!("[ASPACE] FAIL: Space B frames were not fully reusable.");
        return;
    }

    kprintln!("[ASPACE] Space B destroyed; root and data frame reuse verified.");
    kprintln!("[ASPACE] PASS: Address-space destruction verified.");
}

pub fn init() {
    kprintln!("");
    kprintln!("========== AERA MEMORY PROTECTION ==========");

    match enforce_kernel_half_supervisor() {
        Ok(count) => kprintln!(
            "[VM] Upper-half PML4 supervisor policy verified ({} firmware entries hardened).",
            count
        ),
        Err(error) => {
            kprintln!(
                "[VM] FATAL: Kernel-half supervisor hardening failed: {}",
                error
            );
            return;
        }
    }

    match crate::address_space::capture_kernel_root() {
        Ok(root) => {
            kprintln!("[ASPACE] Permanent kernel root captured: {:#018x}", root);
        }
        Err(error) => {
            kprintln!("[ASPACE] ERROR: Could not capture kernel root: {}", error);
            return;
        }
    }

    if let Err(error) = initialize_pat() {
        kprintln!("[VM] ERROR: PAT initialisation failed: {}", error);
        return;
    }

    kprintln!("[VM] PAT support confirmed.");
    kprintln!("[VM] PAT layout installed and verified.");
    kprintln!(
        "[VM] Uncacheable device-memory type available at PAT index {}.",
        PAT_UC_INDEX
    );

    if let Err(error) = enable_cpu_memory_protection() {
        kprintln!("[VM] ERROR: {}", error);
        return;
    }

    kprintln!("[VM] CPU NX support confirmed.");
    kprintln!("[VM] EFER.NXE enabled.");
    kprintln!("[VM] CR0.WP enabled.");

    // D24-B: defer global HHDM NX until the AP has left Limine code.
    kprintln!("[VM] Global HHDM NX deferred until the D24-B AP handoff barrier.");

    if let Err(error) = report_kernel_sections() {
        kprintln!(
            "[VM] ERROR: kernel section mapping inspection failed: {}",
            error
        );
        return;
    }

    kprintln!("========== HHDM KERNEL ALIAS PROTECTION ==========");

    if let Err(error) = protect_kernel_hhdm_aliases() {
        kprintln!("[VM] ERROR: HHDM alias protection failed: {}", error);
        return;
    }

    kprintln!("[VM] Kernel text and rodata HHDM aliases are read-only and NX.");
    kprintln!("[VM] Kernel data and BSS HHDM aliases remain writable and NX.");

    let physical = match allocate_zeroed_frame() {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[VM] ERROR: {}", error);
            return;
        }
    };

    // Populate the frame through its existing HHDM mapping.
    let physical_alias = match hhdm::phys_to_virt(physical) {
        Some(address) => address.cast::<u64>(),
        None => {
            kprintln!("[VM] ERROR: HHDM translation failed.");
            return;
        }
    };

    unsafe {
        core::ptr::write_volatile(physical_alias, TEST_VALUE);
    }

    kprintln!("[VM] Test frame: {:#018x}", physical);

    match map_4k(TEST_VIRTUAL_ADDRESS, physical, TEST_FLAGS) {
        Ok(()) => {
            kprintln!("[VM] Supervisor RW/NX mapping installed.");
        }
        Err(error) => {
            kprintln!("[VM] Mapping failed: {}", error);
            return;
        }
    }

    // Confirm the initial mapping is writable and non-executable.
    match paging::inspect(TEST_VIRTUAL_ADDRESS) {
        Some(mapping) if mapping.writable && !mapping.executable && !mapping.user => {}
        _ => {
            kprintln!("[VM] ERROR: Initial RW/NX mapping verification failed.");
            return;
        }
    }

    kprintln!("[VM] Initial RW/NX permissions verified.");

    // Exercise the reusable permission-change API.
    match protect_4k(
        TEST_VIRTUAL_ADDRESS,
        PageFlags {
            writable: false,
            executable: false,
        },
    ) {
        Ok(()) => {
            kprintln!("[VM] protect_4k changed mapping to RO/NX.");
        }
        Err(error) => {
            kprintln!("[VM] ERROR: protect_4k failed: {}", error);
            return;
        }
    }

    // Read through the new read-only virtual mapping.
    let observed = unsafe { core::ptr::read_volatile(TEST_VIRTUAL_ADDRESS as *const u64) };

    if observed != TEST_VALUE {
        kprintln!("[VM] ERROR: Protected mapping read failed.");
        return;
    }

    kprintln!("[VM] Read through RO mapping verified.");

    match paging::inspect(TEST_VIRTUAL_ADDRESS) {
        Some(mapping) => {
            kprintln!("[VM] Physical address: {:#018x}", mapping.physical_address);

            kprintln!("[VM] Page size: {} KiB", mapping.page_size / 1024);

            kprintln!("[VM] Writable: {}", mapping.writable);

            kprintln!("[VM] User accessible: {}", mapping.user);

            kprintln!("[VM] Executable: {}", mapping.executable);

            if mapping.physical_address != physical
                || mapping.page_size != PAGE_SIZE
                || mapping.writable
                || mapping.user
                || mapping.executable
            {
                kprintln!("[VM] ERROR: Permission verification failed.");
                return;
            }
        }
        None => {
            kprintln!("[VM] ERROR: Mapping not found.");
            return;
        }
    }

    kprintln!("[VM] RO/NX permission bits verified.");

    // Test actual CPU enforcement of supervisor write protection.
    let resume_rip = core::ptr::addr_of!(aera_test_ro_write_resume) as u64;

    kprintln!("[VM] Testing supervisor write protection...");

    unsafe {
        idt::arm_page_fault_recovery(TEST_VIRTUAL_ADDRESS, resume_rip, 0x03);

        aera_test_ro_write(
            TEST_VIRTUAL_ADDRESS as *mut u64,
            TEST_VALUE ^ 0xffff_ffff_ffff_ffff,
        );
    }

    let result = idt::page_fault_test_result();

    if !result.recovered {
        kprintln!("[VM] ERROR: Expected write-protection fault was not recovered.");
        return;
    }

    if result.address != TEST_VIRTUAL_ADDRESS || (result.error_code & 0x1f) != 0x03 {
        kprintln!("[VM] ERROR: Page-fault details did not match the test.");
        return;
    }

    let value_after_fault = unsafe { core::ptr::read_volatile(TEST_VIRTUAL_ADDRESS as *const u64) };

    if value_after_fault != TEST_VALUE {
        kprintln!("[VM] ERROR: Protected page contents changed.");
        return;
    }

    kprintln!("[VM] CPU rejected the supervisor write.");
    kprintln!("[VM] Page-fault error code verified: present + write.");
    kprintln!("[VM] Protected page contents unchanged.");
    kprintln!("[VM] Hardware write protection verified.");

    // Verify that instruction fetches from the NX page are rejected.
    let nx_resume_rip = core::ptr::addr_of!(aera_test_nx_jump_resume) as u64;

    kprintln!("[VM] Testing NX instruction-fetch protection...");

    unsafe {
        idt::arm_page_fault_recovery(TEST_VIRTUAL_ADDRESS, nx_resume_rip, 0x11);

        // JMP does not push a return address, so recovery can safely
        // continue at the instruction immediately following this jump.
        aera_test_nx_jump(TEST_VIRTUAL_ADDRESS as *const u8);
    }

    let nx_result = idt::page_fault_test_result();

    if !nx_result.recovered
        || nx_result.address != TEST_VIRTUAL_ADDRESS
        || (nx_result.error_code & 0x1f) != 0x11
    {
        kprintln!("[VM] ERROR: NX instruction-fetch fault was not verified.");
        return;
    }

    let value_after_nx = unsafe { core::ptr::read_volatile(TEST_VIRTUAL_ADDRESS as *const u64) };

    if value_after_nx != TEST_VALUE {
        kprintln!("[VM] ERROR: NX test changed protected page contents.");
        return;
    }

    kprintln!("[VM] CPU rejected instruction fetch from NX page.");
    kprintln!(
        "[VM] NX page-fault error code verified: {:#x}.",
        nx_result.error_code
    );
    kprintln!("[VM] NX fault recovery verified.");
    kprintln!("[VM] Read-only and NX hardware enforcement verified.");
    // Remove the test mapping after the write and NX enforcement tests.
    kprintln!("[VM] Testing 4 KiB unmapping...");

    let unmapped_physical = match unmap_4k(TEST_VIRTUAL_ADDRESS) {
        Ok(frame) => frame,
        Err(error) => {
            kprintln!("[VM] ERROR: unmap_4k failed: {}", error);
            return;
        }
    };

    if unmapped_physical != physical {
        kprintln!("[VM] ERROR: unmap_4k returned the wrong physical frame.");
        return;
    }

    if paging::inspect(TEST_VIRTUAL_ADDRESS).is_some() {
        kprintln!("[VM] ERROR: Virtual mapping still exists after unmap.");
        return;
    }

    kprintln!(
        "[VM] Mapping removed; physical frame retained at {:#018x}.",
        unmapped_physical
    );

    // A write must now fault as a non-present page, not a protection fault.
    let unmap_resume_rip = core::ptr::addr_of!(aera_test_ro_write_resume) as u64;

    unsafe {
        idt::arm_page_fault_recovery(TEST_VIRTUAL_ADDRESS, unmap_resume_rip, 0x02);

        aera_test_ro_write(TEST_VIRTUAL_ADDRESS as *mut u64, 0x1234_5678_9abc_def0);
    }

    let unmap_result = idt::page_fault_test_result();

    if !unmap_result.recovered
        || unmap_result.address != TEST_VIRTUAL_ADDRESS
        || (unmap_result.error_code & 0x1f) != 0x02
    {
        kprintln!("[VM] ERROR: Unmapped-page fault was not verified.");
        return;
    }

    kprintln!("[VM] CPU rejected access to the unmapped virtual page.");
    kprintln!(
        "[VM] Non-present write fault verified: {:#x}.",
        unmap_result.error_code
    );

    // Unmapping must not release or modify the physical frame.
    let retained_value = unsafe { core::ptr::read_volatile(physical_alias) };

    if retained_value != TEST_VALUE {
        kprintln!("[VM] ERROR: Physical frame was changed or lost.");
        return;
    }

    kprintln!("[VM] Physical frame remains allocated and unchanged.");
    kprintln!("[VM] 4 KiB unmapping verified.");

    kprintln!("[VM] Protection configuration verified.");

    test_kernel_address_space();
}
