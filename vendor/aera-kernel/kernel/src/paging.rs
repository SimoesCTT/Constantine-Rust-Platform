use crate::{hhdm, kprintln};

const ENTRIES_PER_TABLE: usize = 512;
const ADDRESS_MASK: u64 = 0x000f_ffff_ffff_f000;
const HUGE_PAGE: u64 = 1 << 7;
const NX: u64 = 1 << 63;

const PAGE_4K: u64 = 4096;
const PAGE_2M: u64 = 2 * 1024 * 1024;
const PAGE_1G: u64 = 1024 * 1024 * 1024;

#[derive(Clone, Copy)]
pub struct MappingInfo {
    pub physical_address: u64,
    pub page_size: u64,
    pub writable: bool,
    pub user: bool,
    pub executable: bool,
}

fn read_entry(table_physical: u64, index: usize) -> Option<u64> {
    if index >= ENTRIES_PER_TABLE {
        return None;
    }

    let offset = (index as u64).checked_mul(8)?;
    let physical = table_physical.checked_add(offset)?;
    let virtual_address = hhdm::phys_to_virt(physical)?;

    Some(unsafe { core::ptr::read_volatile(virtual_address.cast::<u64>()) })
}

fn mapping_info(
    physical_base: u64,
    offset: u64,
    page_size: u64,
    writable: bool,
    user: bool,
    executable: bool,
) -> MappingInfo {
    MappingInfo {
        physical_address: physical_base | offset,
        page_size,
        writable,
        user,
        executable,
    }
}

/// Read-only inspection of the active four-level page tables.
/// Effective permissions are the intersection of all four levels.
pub fn inspect_root(pml4_physical: u64, virtual_address: u64) -> Option<MappingInfo> {
    let upper = virtual_address >> 48;
    let sign_bit = (virtual_address >> 47) & 1;

    if (sign_bit == 0 && upper != 0) || (sign_bit == 1 && upper != 0xffff) {
        return None;
    }

    if pml4_physical == 0 || pml4_physical & 0xfff != 0 || pml4_physical & !ADDRESS_MASK != 0 {
        return None;
    }

    let pml4_index = ((virtual_address >> 39) & 0x1ff) as usize;
    let pdpt_index = ((virtual_address >> 30) & 0x1ff) as usize;
    let pd_index = ((virtual_address >> 21) & 0x1ff) as usize;
    let pt_index = ((virtual_address >> 12) & 0x1ff) as usize;

    let pml4e = read_entry(pml4_physical, pml4_index)?;

    if pml4e & 1 == 0 || pml4e & HUGE_PAGE != 0 {
        return None;
    }

    let mut writable = pml4e & 2 != 0;
    let mut user = pml4e & 4 != 0;
    let mut executable = pml4e & NX == 0;

    let pdpte = read_entry(pml4e & ADDRESS_MASK, pdpt_index)?;

    if pdpte & 1 == 0 {
        return None;
    }

    writable &= pdpte & 2 != 0;
    user &= pdpte & 4 != 0;
    executable &= pdpte & NX == 0;

    if pdpte & HUGE_PAGE != 0 {
        let base = pdpte & 0x000f_ffff_c000_0000;
        let offset = virtual_address & (PAGE_1G - 1);

        return Some(mapping_info(
            base, offset, PAGE_1G, writable, user, executable,
        ));
    }

    let pde = read_entry(pdpte & ADDRESS_MASK, pd_index)?;

    if pde & 1 == 0 {
        return None;
    }

    writable &= pde & 2 != 0;
    user &= pde & 4 != 0;
    executable &= pde & NX == 0;

    if pde & HUGE_PAGE != 0 {
        let base = pde & 0x000f_ffff_ffe0_0000;
        let offset = virtual_address & (PAGE_2M - 1);

        return Some(mapping_info(
            base, offset, PAGE_2M, writable, user, executable,
        ));
    }

    let pte = read_entry(pde & ADDRESS_MASK, pt_index)?;

    if pte & 1 == 0 {
        return None;
    }

    writable &= pte & 2 != 0;
    user &= pte & 4 != 0;
    executable &= pte & NX == 0;

    let base = pte & ADDRESS_MASK;
    let offset = virtual_address & (PAGE_4K - 1);

    Some(mapping_info(
        base, offset, PAGE_4K, writable, user, executable,
    ))
}

/// Inspects a mapping in the currently active address space.
pub fn inspect(virtual_address: u64) -> Option<MappingInfo> {
    let cr3: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );
    }

    inspect_root(cr3 & ADDRESS_MASK, virtual_address)
}

fn report_mapping(name: &str, virtual_address: u64) {
    match inspect(virtual_address) {
        Some(mapping) => {
            kprintln!("[PAGING] {}:", name);
            kprintln!("[PAGING]   Virtual:  {:#018x}", virtual_address);
            kprintln!("[PAGING]   Physical: {:#018x}", mapping.physical_address);
            kprintln!("[PAGING]   Page size: {} KiB", mapping.page_size / 1024);
            kprintln!("[PAGING]   Writable: {}", mapping.writable);
            kprintln!("[PAGING]   User: {}", mapping.user);
            kprintln!("[PAGING]   Executable: {}", mapping.executable);
        }
        None => {
            kprintln!("[PAGING] {}: not mapped or not accessible", name);
        }
    }
}

pub fn init() {
    kprintln!("");
    kprintln!("========== AERA VIRTUAL MEMORY ==========");

    let cr3: u64;
    let cr4: u64;
    let rflags: u64;
    let stack_pointer: u64;

    unsafe {
        core::arch::asm!(
            "mov {}, cr3",
            out(reg) cr3,
            options(nomem, nostack, preserves_flags)
        );

        core::arch::asm!(
            "mov {}, cr4",
            out(reg) cr4,
            options(nomem, nostack, preserves_flags)
        );

        core::arch::asm!(
            "pushfq",
            "pop {}",
            out(reg) rflags,
            options(nomem, preserves_flags)
        );

        core::arch::asm!(
            "mov {}, rsp",
            out(reg) stack_pointer,
            options(nomem, nostack, preserves_flags)
        );
    }

    let pcide = cr4 & (1 << 17) != 0;
    let pge = cr4 & (1 << 7) != 0;
    let la57 = cr4 & (1 << 12) != 0;
    let interrupts_enabled = rflags & (1 << 9) != 0;

    if la57 {
        kprintln!("[PAGING] ERROR: Five-level paging is enabled.");
        return;
    }

    kprintln!("[PAGING] Active CR3: {:#018x}", cr3);
    kprintln!(
        "[PAGING] PML4 physical address: {:#018x}",
        cr3 & ADDRESS_MASK
    );

    kprintln!("[PAGING] CR4.PCIDE: {}", pcide);
    kprintln!("[PAGING] CR4.PGE: {}", pge);
    kprintln!("[PAGING] CR4.LA57: {}", la57);
    kprintln!("[PAGING] RFLAGS.IF: {}", interrupts_enabled);

    let kernel_address = crate::kmain as *const () as usize as u64;
    report_mapping("Kernel entry", kernel_address);
    report_mapping("Current stack", stack_pointer);

    if let Some(offset) = hhdm::offset() {
        if let Some(address) = offset.checked_add(0x0010_0000) {
            report_mapping("HHDM test frame", address);
        }
    }

    kprintln!("[PAGING] Read-only page-table inspection complete.");
}
