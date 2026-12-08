//! Aera ELF64 executable loader.
//! Supports static ET_EXEC x86-64 images without dynamic linking.

use crate::{
    address_space::{AddressSpace, UserPageFlags},
    hhdm, kprintln,
};

const PAGE: u64 = 4096;
const USER_LIMIT: u64 = 0x0000_8000_0000_0000;

const STACK_PAGE: u64 = 0x0080_1000;
const STACK_TOP: u64 = 0x0080_2000;
const STACK_WORDS: [u64; 6] = [0, 0, 0, 0, 0, 0];

const PT_LOAD: u32 = 1;
const PT_DYNAMIC: u32 = 2;
const PT_INTERP: u32 = 3;

const PF_X: u32 = 1;
const PF_W: u32 = 2;
const PF_R: u32 = 4;

const EHDR_SIZE: usize = 64;
const PHDR_SIZE: usize = 56;
const MAX_PHDRS: usize = 16;

struct ParsedElf {
    entry: u64,
    phoff: usize,
    phnum: usize,
}

#[derive(Clone, Copy)]
struct ProgramHeader {
    kind: u32,
    flags: u32,
    offset: u64,
    vaddr: u64,
    filesz: u64,
    memsz: u64,
    align: u64,
}

pub(crate) struct LoadedProgram {
    pub space: AddressSpace,
    pub entry: u64,
    pub stack_pointer: u64,
    pub segments: usize,
    pub code_frame: u64,
}

fn u16_at(data: &[u8], at: usize) -> Result<u16, &'static str> {
    let b = data
        .get(at..at.checked_add(2).ok_or("ELF offset overflow")?)
        .ok_or("Truncated ELF field")?;
    Ok(u16::from_le_bytes([b[0], b[1]]))
}

fn u32_at(data: &[u8], at: usize) -> Result<u32, &'static str> {
    let b = data
        .get(at..at.checked_add(4).ok_or("ELF offset overflow")?)
        .ok_or("Truncated ELF field")?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn u64_at(data: &[u8], at: usize) -> Result<u64, &'static str> {
    let b = data
        .get(at..at.checked_add(8).ok_or("ELF offset overflow")?)
        .ok_or("Truncated ELF field")?;
    Ok(u64::from_le_bytes([
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
    ]))
}

fn read_phdr(image: &[u8], phoff: usize, index: usize) -> Result<ProgramHeader, &'static str> {
    let at = phoff
        .checked_add(index.checked_mul(PHDR_SIZE).ok_or("ELF table overflow")?)
        .ok_or("ELF table overflow")?;

    Ok(ProgramHeader {
        kind: u32_at(image, at)?,
        flags: u32_at(image, at + 4)?,
        offset: u64_at(image, at + 8)?,
        vaddr: u64_at(image, at + 16)?,
        filesz: u64_at(image, at + 32)?,
        memsz: u64_at(image, at + 40)?,
        align: u64_at(image, at + 48)?,
    })
}

fn page_ceil(value: u64) -> Result<u64, &'static str> {
    value
        .checked_add(PAGE - 1)
        .map(|v| v & !(PAGE - 1))
        .ok_or("ELF page range overflow")
}

fn page_range(ph: ProgramHeader) -> Result<(u64, u64), &'static str> {
    let end = ph
        .vaddr
        .checked_add(ph.memsz)
        .ok_or("ELF virtual range overflow")?;

    Ok((ph.vaddr & !(PAGE - 1), page_ceil(end)?))
}

fn validate_segment(image: &[u8], ph: ProgramHeader) -> Result<(), &'static str> {
    if ph.memsz == 0 || ph.filesz > ph.memsz {
        return Err("Invalid ELF segment sizes");
    }

    if ph.flags & !(PF_R | PF_W | PF_X) != 0 {
        return Err("Unsupported ELF segment flags");
    }

    if ph.flags & PF_R == 0 {
        return Err("Unreadable ELF segments are unsupported");
    }

    if ph.flags & PF_W != 0 && ph.flags & PF_X != 0 {
        return Err("ELF writable-executable segment rejected");
    }

    let file_end = ph
        .offset
        .checked_add(ph.filesz)
        .ok_or("ELF file range overflow")?;

    if file_end > image.len() as u64 {
        return Err("ELF segment extends beyond file");
    }

    let memory_end = ph
        .vaddr
        .checked_add(ph.memsz)
        .ok_or("ELF memory range overflow")?;

    if ph.vaddr < PAGE || memory_end > USER_LIMIT {
        return Err("ELF segment outside permitted user address range");
    }

    if ph.align > 1 {
        if !ph.align.is_power_of_two() || ph.vaddr % ph.align != ph.offset % ph.align {
            return Err("Invalid ELF segment alignment");
        }
    }

    let (start, end) = page_range(ph)?;

    if start < STACK_TOP && end > STACK_PAGE {
        return Err("ELF segment overlaps initial user stack");
    }

    Ok(())
}

fn parse(image: &[u8]) -> Result<ParsedElf, &'static str> {
    if image.len() < EHDR_SIZE {
        return Err("Truncated ELF header");
    }

    if image[0..4] != [0x7f, b'E', b'L', b'F'] {
        return Err("Invalid ELF magic");
    }

    if image[4] != 2 || image[5] != 1 || image[6] != 1 {
        return Err("ELF must be 64-bit little-endian version 1");
    }

    if u16_at(image, 16)? != 2 {
        return Err("Only static ELF ET_EXEC is supported");
    }

    if u16_at(image, 18)? != 62 {
        return Err("ELF architecture is not x86-64");
    }

    if u32_at(image, 20)? != 1
        || u16_at(image, 52)? as usize != EHDR_SIZE
        || u16_at(image, 54)? as usize != PHDR_SIZE
    {
        return Err("Invalid ELF header structure");
    }

    let entry = u64_at(image, 24)?;
    let phoff =
        usize::try_from(u64_at(image, 32)?).map_err(|_| "ELF program-header offset overflow")?;

    let phnum = u16_at(image, 56)? as usize;

    if phnum == 0 || phnum > MAX_PHDRS {
        return Err("Invalid ELF program-header count");
    }

    let table_size = phnum
        .checked_mul(PHDR_SIZE)
        .ok_or("ELF program-header table overflow")?;

    let table_end = phoff
        .checked_add(table_size)
        .ok_or("ELF program-header table overflow")?;

    if phoff < EHDR_SIZE || table_end > image.len() {
        return Err("ELF program-header table outside file");
    }

    let mut load_count = 0usize;
    let mut entry_is_executable = false;

    for i in 0..phnum {
        let ph = read_phdr(image, phoff, i)?;

        if ph.kind == PT_DYNAMIC || ph.kind == PT_INTERP {
            return Err("Dynamic ELF linking is not supported");
        }

        if ph.kind != PT_LOAD {
            continue;
        }

        validate_segment(image, ph)?;

        let (start, end) = page_range(ph)?;

        for j in 0..i {
            let previous = read_phdr(image, phoff, j)?;

            if previous.kind == PT_LOAD {
                let (old_start, old_end) = page_range(previous)?;

                if start < old_end && old_start < end {
                    return Err("Overlapping ELF load-segment pages");
                }
            }
        }

        let memory_end = ph.vaddr + ph.memsz;

        if ph.flags & PF_X != 0 && entry >= ph.vaddr && entry < memory_end {
            entry_is_executable = true;
        }

        load_count += 1;
    }

    if load_count == 0 || !entry_is_executable {
        return Err("ELF entry is not inside an executable load segment");
    }

    Ok(ParsedElf {
        entry,
        phoff,
        phnum,
    })
}

fn load_segments(
    image: &[u8],
    parsed: &ParsedElf,
    space: &mut AddressSpace,
) -> Result<(usize, u64), &'static str> {
    let mut count = 0;
    let mut entry_code_frame = 0u64;

    for i in 0..parsed.phnum {
        let ph = read_phdr(image, parsed.phoff, i)?;

        if ph.kind != PT_LOAD {
            continue;
        }

        let (start, end) = page_range(ph)?;
        let file_end = ph.vaddr + ph.filesz;

        let mut page = start;

        while page < end {
            let frame = space.map_zeroed_user_page(
                page,
                UserPageFlags {
                    writable: ph.flags & PF_W != 0,
                    executable: ph.flags & PF_X != 0,
                },
            )?;

            let destination =
                hhdm::phys_to_virt(frame).ok_or("ELF destination frame has no HHDM mapping")?;
            if ph.flags & PF_X != 0
                && parsed.entry >= start
                && parsed.entry < end
                && page == (parsed.entry & !(PAGE - 1))
            {
                entry_code_frame = frame;
            }

            let copy_start = core::cmp::max(page, ph.vaddr);
            let copy_end = core::cmp::min(page + PAGE, file_end);

            if copy_start < copy_end {
                let source_offset = (ph.offset + copy_start - ph.vaddr) as usize;
                let destination_offset = (copy_start - page) as usize;
                let length = (copy_end - copy_start) as usize;

                unsafe {
                    core::ptr::copy_nonoverlapping(
                        image.as_ptr().add(source_offset),
                        destination.add(destination_offset),
                        length,
                    );
                }
            }

            // Uncopied memory remains zero from map_zeroed_user_page().
            page += PAGE;
        }

        count += 1;
    }

    if entry_code_frame == 0 {
        return Err("ELF entry point has no executable backing frame");
    }
    Ok((count, entry_code_frame))
}

pub(crate) fn load(image: &[u8]) -> Result<LoadedProgram, &'static str> {
    let parsed = parse(image)?;
    let mut space = AddressSpace::create_kernel()?;

    let result = (|| -> Result<(usize, u64, u64), &'static str> {
        let (segments, code_frame) = load_segments(image, &parsed, &mut space)?;

        let stack_frame = space.map_zeroed_user_page(
            STACK_PAGE,
            UserPageFlags {
                writable: true,
                executable: false,
            },
        )?;

        let stack =
            hhdm::phys_to_virt(stack_frame).ok_or("User stack frame has no HHDM mapping")?;

        let stack_bytes = core::mem::size_of_val(&STACK_WORDS);
        let stack_pointer = STACK_TOP - stack_bytes as u64;

        unsafe {
            core::ptr::copy_nonoverlapping(
                STACK_WORDS.as_ptr(),
                stack
                    .add((stack_pointer - STACK_PAGE) as usize)
                    .cast::<u64>(),
                STACK_WORDS.len(),
            );
        }

        Ok((segments, stack_pointer, code_frame))
    })();

    match result {
        Ok((segments, stack_pointer, code_frame)) => Ok(LoadedProgram {
            space,
            entry: parsed.entry,
            stack_pointer,
            segments,
            code_frame,
        }),

        Err(error) => {
            if space.destroy().is_err() {
                return Err("ELF loading failed and address-space rollback failed");
            }
            Err(error)
        }
    }
}

pub(crate) fn create_test_process() -> Result<u64, &'static str> {
    let loaded = load(&TEST_ELF)?;
    let code_alias = match hhdm::phys_to_virt(loaded.code_frame) {
        Some(pointer) => pointer,
        None => {
            let mut failed_space = loaded.space;
            if failed_space.destroy().is_err() {
                return Err("ELF test code translation failed and cleanup failed");
            }
            return Err("ELF test code frame has no HHDM mapping");
        }
    };
    if let Err(error) = unsafe { crate::fpu::install_user_test_code(code_alias, 0x200) } {
        let mut failed_space = loaded.space;
        if failed_space.destroy().is_err() {
            return Err("ELF FPU test patch failed and address-space cleanup failed");
        }
        return Err(error);
    }

    let entry = loaded.entry;
    let stack_pointer = loaded.stack_pointer;
    let mut space_slot = Some(loaded.space);

    let creation = crate::process::with_process_manager(|manager| {
        manager.create(
            space_slot
                .take()
                .expect("ELF address-space ownership invariant"),
            entry,
            stack_pointer,
        )
    });

    match creation {
        Ok(Ok(pid)) => {
            kprintln!(
                "[ELF] PASS: ELF64 loaded: {} PT_LOAD segments, entry={:#x}, stack={:#x}.",
                loaded.segments,
                entry,
                stack_pointer
            );
            kprintln!("[ELF] PASS: Process PID {} created from ELF image.", pid);
            Ok(pid)
        }

        Ok(Err((mut failed_space, error))) => {
            if failed_space.destroy().is_err() {
                return Err("ELF process creation failed; cleanup also failed");
            }
            Err(error)
        }

        Err(error) => {
            if let Some(mut failed_space) = space_slot {
                if failed_space.destroy().is_err() {
                    return Err("ELF manager access failed; cleanup also failed");
                }
            }
            Err(error)
        }
    }
}

pub(crate) fn test_validation() -> Result<(), &'static str> {
    parse(&TEST_ELF)?;

    let mut bad_magic = TEST_ELF;
    bad_magic[0] = 0;

    if parse(&bad_magic).is_ok() {
        return Err("ELF parser accepted invalid magic");
    }

    let mut bad_permissions = TEST_ELF;
    bad_permissions[68] = 7;

    if parse(&bad_permissions).is_ok() {
        return Err("ELF parser accepted a W+X segment");
    }

    if parse(&TEST_ELF[..63]).is_ok() {
        return Err("ELF parser accepted a truncated header");
    }

    Ok(())
}

// Minimal static ELF64 executable used for actual QEMU process execution.
// It exercises Write, Yield, unknown syscall, EBADF, EFAULT and Exit.

const TEST_CODE: &[u8] = &[
    // FPU/SSE state is held across timer preemption, then checked again after Yield.
    0xBF, 0x11, 0x11, 0x11, 0x11, 0xBE, 0x01, 0x00, 0x00, 0x00, 0xE8, 0xF1, 0x01, 0x00, 0x00, 0xB9,
    0xFF, 0xFF, 0xFF, 0x03, 0xF3, 0x90, 0xFF, 0xC9, 0x75, 0xFA, 0xBF, 0x11, 0x11, 0x11, 0x11, 0xBE,
    0x01, 0x00, 0x00, 0x00, 0xE8, 0xF7, 0x01, 0x00, 0x00, 0xB8, 0x07, 0x00, 0x00, 0x00, 0xBF, 0x01,
    0x00, 0x00, 0x00, 0xBE, 0x00, 0x01, 0x40, 0x00, 0xBA, 0x2A, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xB8,
    0x00, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xBF, 0x11, 0x11, 0x11, 0x11, 0xBE, 0x01, 0x00, 0x00, 0x00,
    0x48, 0xB8, 0x20, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xD0, 0xB8, 0xEF, 0xBE, 0xAD,
    0xDE, 0xCD, 0x80, 0xB8, 0x07, 0x00, 0x00, 0x00, 0xBF, 0x09, 0x00, 0x00, 0x00, 0xBE, 0x00, 0x01,
    0x40, 0x00, 0xBA, 0x12, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xB8, 0x07, 0x00, 0x00, 0x00, 0xBF, 0x01,
    0x00, 0x00, 0x00, 0xBE, 0x00, 0x00, 0x00, 0x90, 0xBA, 0x12, 0x00, 0x00, 0x00, 0xCD, 0x80, 0xB8,
    0x08, 0x00, 0x00, 0x00, 0xBF, 0x00, 0x00, 0x00, 0x00, 0xCD, 0x80,
];

const FPU_TEST_ROUTINES: &[u8] = &[
    0x66, 0x0F, 0x6E, 0xC7, 0x66, 0x0F, 0x70, 0xC0, 0x00, 0x85, 0xF6, 0x74, 0x03, 0xD9, 0xE8, 0xC3,
    0xD9, 0xEE, 0xC3, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90,
    0x66, 0x0F, 0x6E, 0xD7, 0x66, 0x0F, 0x70, 0xD2, 0x00, 0x66, 0x0F, 0x76, 0xD0, 0x66, 0x0F, 0xD7,
    0xC2, 0x3D, 0xFF, 0xFF, 0x00, 0x00, 0x75, 0x23, 0xDD, 0x54, 0x24, 0xF8, 0x85, 0xF6, 0x74, 0x12,
    0x48, 0xB8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F, 0x48, 0x39, 0x44, 0x24, 0xF8, 0x75,
    0x0A, 0xC3, 0x48, 0x83, 0x7C, 0x24, 0xF8, 0x00, 0x75, 0x01, 0xC3, 0x0F, 0x0B,
];

const fn put16(out: &mut [u8], at: usize, value: u16) {
    out[at] = value as u8;
    out[at + 1] = (value >> 8) as u8;
}

const fn put32(out: &mut [u8], at: usize, value: u32) {
    let mut i = 0;
    while i < 4 {
        out[at + i] = (value >> (i * 8)) as u8;
        i += 1;
    }
}

const fn put64(out: &mut [u8], at: usize, value: u64) {
    let mut i = 0;
    while i < 8 {
        out[at + i] = (value >> (i * 8)) as u8;
        i += 1;
    }
}

const fn build_test_elf() -> [u8; 0x1268] {
    let mut out = [0u8; 0x1268];

    out[0] = 0x7f;
    out[1] = b'E';
    out[2] = b'L';
    out[3] = b'F';
    out[4] = 2;
    out[5] = 1;
    out[6] = 1;

    put16(&mut out, 16, 2);
    put16(&mut out, 18, 62);
    put32(&mut out, 20, 1);
    put64(&mut out, 24, 0x0040_0000);
    put64(&mut out, 32, 64);
    put16(&mut out, 52, 64);
    put16(&mut out, 54, 56);
    put16(&mut out, 56, 2);

    // Executable segment: RO/X.
    put32(&mut out, 64, PT_LOAD);
    put32(&mut out, 68, PF_R | PF_X);
    put64(&mut out, 72, 0x1000);
    put64(&mut out, 80, 0x0040_0000);
    put64(&mut out, 96, 0x260);
    put64(&mut out, 104, 0x300);
    put64(&mut out, 112, 0x1000);

    // Data segment: RW/NX.
    put32(&mut out, 120, PT_LOAD);
    put32(&mut out, 124, PF_R | PF_W);
    put64(&mut out, 128, 0x1260);
    put64(&mut out, 136, 0x0040_1000);
    put64(&mut out, 152, 8);
    put64(&mut out, 160, 0x100);
    put64(&mut out, 168, 1);

    let mut i = 0;
    while i < TEST_CODE.len() {
        out[0x1000 + i] = TEST_CODE[i];
        i += 1;
    }

    let message = b"AERA ABI write OK\nCPU extended-state PASS\n";
    i = 0;
    while i < message.len() {
        out[0x1100 + i] = message[i];
        i += 1;
    }

    i = 0;
    while i < FPU_TEST_ROUTINES.len() {
        out[0x1200 + i] = FPU_TEST_ROUTINES[i];
        i += 1;
    }

    out[0x1260] = 0xA3;
    out[0x1261] = 0xEA;
    out[0x1262] = 0x20;
    out[0x1263] = 0x26;
    out[0x1264] = 0xCA;
    out[0x1265] = 0xFE;
    out[0x1266] = 0xBE;
    out[0x1267] = 0xEF;

    out
}

static TEST_ELF: [u8; 0x1268] = build_test_elf();

// Static Linux x86-64 L2-A smoke image. It checks getpid, anonymous private
// mmap/munmap, mprotect, per-process FS-base TLS, brk growth/shrink, write and exit.
const fn build_linux_test_elf() -> [u8; 0x1200] {
    let mut out = [0u8; 0x1200];
    out[0] = 0x7f;
    out[1] = b'E';
    out[2] = b'L';
    out[3] = b'F';
    out[4] = 2;
    out[5] = 1;
    out[6] = 1;
    put16(&mut out, 16, 2);
    put16(&mut out, 18, 62);
    put32(&mut out, 20, 1);
    put64(&mut out, 24, 0x0040_0000);
    put64(&mut out, 32, 64);
    put16(&mut out, 52, 64);
    put16(&mut out, 54, 56);
    put16(&mut out, 56, 1);
    put32(&mut out, 64, PT_LOAD);
    put32(&mut out, 68, PF_R | PF_X);
    put64(&mut out, 72, 0x1000);
    put64(&mut out, 80, 0x0040_0000);
    put64(&mut out, 96, 0x200);
    put64(&mut out, 104, 0x200);
    put64(&mut out, 112, 0x1000);

    // Machine code assembled from doc/linux-l2-a-smoke.S.
    let code: [u8; 439] = [
        0xb8, 0x27, 0x00, 0x00, 0x00, 0x0f, 0x05, 0x48, 0x85, 0xc0, 0x0f, 0x84, 0x3b, 0x01, 0x00,
        0x00, 0xb8, 0x09, 0x00, 0x00, 0x00, 0x31, 0xff, 0xbe, 0x00, 0x10, 0x00, 0x00, 0xba, 0x03,
        0x00, 0x00, 0x00, 0x41, 0xba, 0x22, 0x00, 0x00, 0x00, 0x49, 0xc7, 0xc0, 0xff, 0xff, 0xff,
        0xff, 0x45, 0x31, 0xc9, 0x0f, 0x05, 0x48, 0x85, 0xc0, 0x0f, 0x88, 0x0f, 0x01, 0x00, 0x00,
        0x49, 0x89, 0xc4, 0xb8, 0x9e, 0x00, 0x00, 0x00, 0xbf, 0x02, 0x10, 0x00, 0x00, 0x4c, 0x89,
        0xe6, 0x0f, 0x05, 0x48, 0x85, 0xc0, 0x0f, 0x85, 0xf4, 0x00, 0x00, 0x00, 0xb8, 0x9e, 0x00,
        0x00, 0x00, 0xbf, 0x03, 0x10, 0x00, 0x00, 0x4c, 0x89, 0xe6, 0x0f, 0x05, 0x48, 0x85, 0xc0,
        0x0f, 0x85, 0xdc, 0x00, 0x00, 0x00, 0x4d, 0x39, 0x24, 0x24, 0x0f, 0x85, 0xd2, 0x00, 0x00,
        0x00, 0xb8, 0x9e, 0x00, 0x00, 0x00, 0xbf, 0x02, 0x10, 0x00, 0x00, 0x31, 0xf6, 0x0f, 0x05,
        0x48, 0x85, 0xc0, 0x0f, 0x85, 0xbb, 0x00, 0x00, 0x00, 0xb8, 0x0a, 0x00, 0x00, 0x00, 0x4c,
        0x89, 0xe7, 0xbe, 0x00, 0x10, 0x00, 0x00, 0x31, 0xd2, 0x0f, 0x05, 0x48, 0x85, 0xc0, 0x0f,
        0x85, 0xa1, 0x00, 0x00, 0x00, 0xb8, 0x0a, 0x00, 0x00, 0x00, 0x4c, 0x89, 0xe7, 0xbe, 0x00,
        0x10, 0x00, 0x00, 0xba, 0x01, 0x00, 0x00, 0x00, 0x0f, 0x05, 0x48, 0x85, 0xc0, 0x0f, 0x85,
        0x84, 0x00, 0x00, 0x00, 0xb8, 0x0a, 0x00, 0x00, 0x00, 0x4c, 0x89, 0xe7, 0xbe, 0x00, 0x10,
        0x00, 0x00, 0xba, 0x03, 0x00, 0x00, 0x00, 0x0f, 0x05, 0x48, 0x85, 0xc0, 0x75, 0x6b, 0x41,
        0xc6, 0x04, 0x24, 0x5a, 0x4c, 0x89, 0xe7, 0xbe, 0x00, 0x10, 0x00, 0x00, 0xb8, 0x0b, 0x00,
        0x00, 0x00, 0x0f, 0x05, 0x48, 0x85, 0xc0, 0x75, 0x52, 0xb8, 0x0c, 0x00, 0x00, 0x00, 0x31,
        0xff, 0x0f, 0x05, 0x48, 0x89, 0xc3, 0x48, 0x8d, 0xbb, 0x00, 0x10, 0x00, 0x00, 0xb8, 0x0c,
        0x00, 0x00, 0x00, 0x0f, 0x05, 0x48, 0x39, 0xf8, 0x75, 0x33, 0xc6, 0x03, 0x33, 0x48, 0x89,
        0xdf, 0xb8, 0x0c, 0x00, 0x00, 0x00, 0x0f, 0x05, 0x48, 0x39, 0xd8, 0x75, 0x21, 0xb8, 0x01,
        0x00, 0x00, 0x00, 0xbf, 0x01, 0x00, 0x00, 0x00, 0x48, 0x8d, 0x35, 0x45, 0x00, 0x00, 0x00,
        0xba, 0x37, 0x00, 0x00, 0x00, 0x0f, 0x05, 0xb8, 0x3c, 0x00, 0x00, 0x00, 0x31, 0xff, 0x0f,
        0x05, 0xb8, 0x3c, 0x00, 0x00, 0x00, 0xbf, 0x01, 0x00, 0x00, 0x00, 0x0f, 0x05, 0xeb, 0xfe,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x41, 0x45, 0x52, 0x41, 0x20, 0x4c,
        0x69, 0x6e, 0x75, 0x78, 0x20, 0x41, 0x42, 0x49, 0x20, 0x4c, 0x32, 0x2d, 0x41, 0x3a, 0x20,
        0x6d, 0x6d, 0x61, 0x70, 0x2f, 0x6d, 0x75, 0x6e, 0x6d, 0x61, 0x70, 0x2f, 0x6d, 0x70, 0x72,
        0x6f, 0x74, 0x65, 0x63, 0x74, 0x2f, 0x62, 0x72, 0x6b, 0x2f, 0x54, 0x4c, 0x53, 0x20, 0x50,
        0x41, 0x53, 0x53, 0x0a,
    ];
    let mut i = 0;
    while i < code.len() {
        out[0x1000 + i] = code[i];
        i += 1;
    }
    out
}

static LINUX_TEST_ELF: [u8; 0x1200] = build_linux_test_elf();

// L2-B embedded executable registry: this is a real ELF image replacement
// test, but not yet arbitrary VFS path lookup or file-backed ELF loading.
const fn build_linux_l2b_elf(code: &[u8]) -> [u8; 0x1200] {
    let mut out = [0u8; 0x1200];
    out[0] = 0x7f;
    out[1] = b'E';
    out[2] = b'L';
    out[3] = b'F';
    out[4] = 2;
    out[5] = 1;
    out[6] = 1;
    put16(&mut out, 16, 2);
    put16(&mut out, 18, 62);
    put32(&mut out, 20, 1);
    put64(&mut out, 24, 0x0040_0000);
    put64(&mut out, 32, 64);
    put16(&mut out, 52, 64);
    put16(&mut out, 54, 56);
    put16(&mut out, 56, 1);
    put32(&mut out, 64, PT_LOAD);
    put32(&mut out, 68, PF_R | PF_X);
    put64(&mut out, 72, 0x1000);
    put64(&mut out, 80, 0x0040_0000);
    put64(&mut out, 96, 0x200);
    put64(&mut out, 104, 0x200);
    put64(&mut out, 112, 0x1000);
    let mut i = 0;
    while i < code.len() && i < 0x200 {
        out[0x1000 + i] = code[i];
        i += 1;
    }
    out
}

static LINUX_L2B_PARENT_ELF: [u8; 0x1200] =
    build_linux_l2b_elf(include_bytes!("../../doc/linux-l2-b-parent.bin"));
static LINUX_L2B_CHILD_ELF: [u8; 0x1200] =
    build_linux_l2b_elf(include_bytes!("../../doc/linux-l2-b-child.bin"));

pub(crate) fn load_linux_exec_image(path: &str) -> Result<LoadedProgram, &'static str> {
    match path {
        "/bin/aera-l2b-child" => load(&LINUX_L2B_CHILD_ELF),
        _ => Err("Linux executable path not found"),
    }
}

pub(crate) fn create_linux_l2b_test_process() -> Result<u64, &'static str> {
    let loaded = load(&LINUX_L2B_PARENT_ELF)?;
    let entry = loaded.entry;
    let stack_pointer = loaded.stack_pointer;
    let mut space_slot = Some(loaded.space);
    let creation = crate::process::with_process_manager(|manager| {
        manager
            .create(
                space_slot
                    .take()
                    .expect("Linux L2-B address-space ownership invariant"),
                entry,
                stack_pointer,
            )
            .map(|pid| {
                // This short-lived ABI test is not one of the two workloads used
                // to prove timer-driven round-robin service. Exempt it before it
                // can be dispatched, while retaining normal exit/reap validation.
                manager
                    .get_mut(pid)
                    .expect("newly created Linux L2-B process must remain present")
                    .requires_scheduler_service = false;
                pid
            })
    });
    match creation {
        Ok(Ok(pid)) => {
            kprintln!("[LINUX-ABI] PASS: L2-B execve parent PID {} loaded.", pid);
            Ok(pid)
        }
        Ok(Err((mut failed_space, error))) => {
            if failed_space.destroy().is_err() {
                return Err("Linux L2-B process creation failed and cleanup failed");
            }
            Err(error)
        }
        Err(error) => {
            if let Some(mut failed_space) = space_slot {
                if failed_space.destroy().is_err() {
                    return Err("Linux L2-B manager access failed and cleanup failed");
                }
            }
            Err(error)
        }
    }
}

pub(crate) fn create_linux_test_process() -> Result<u64, &'static str> {
    let loaded = load(&LINUX_TEST_ELF)?;
    let entry = loaded.entry;
    let stack_pointer = loaded.stack_pointer;
    let mut space_slot = Some(loaded.space);
    let creation = crate::process::with_process_manager(|manager| {
        manager
            .create(
                space_slot
                    .take()
                    .expect("Linux ELF address-space ownership invariant"),
                entry,
                stack_pointer,
            )
            .map(|pid| {
                // Linux ABI smoke tests have their own syscall acceptance checks;
                // they are not part of the two-process timer-service benchmark.
                // Set the role before publishing the PID to the scheduler.
                manager
                    .get_mut(pid)
                    .expect("newly created Linux ABI process must remain present")
                    .requires_scheduler_service = false;
                pid
            })
    });
    match creation {
        Ok(Ok(pid)) => {
            kprintln!(
                "[LINUX-ABI] PASS: static ELF64 process PID {} loaded for SYSCALL smoke test.",
                pid
            );
            Ok(pid)
        }
        Ok(Err((mut failed_space, error))) => {
            if failed_space.destroy().is_err() {
                return Err("Linux ELF process creation failed and cleanup failed");
            }
            Err(error)
        }
        Err(error) => {
            if let Some(mut failed_space) = space_slot {
                if failed_space.destroy().is_err() {
                    return Err("Linux ELF manager access failed and cleanup failed");
                }
            }
            Err(error)
        }
    }
}
