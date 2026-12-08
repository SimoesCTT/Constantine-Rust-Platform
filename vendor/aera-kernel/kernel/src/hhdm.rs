use crate::kprintln;

const HHDM_REQUEST_ID: [u64; 4] = [
    0xc7b1_dd30_df4c_8b88,
    0x0a82_e883_a194_f07b,
    0x48dc_f1cb_8ad2_b852,
    0x6398_4e95_9a98_244b,
];

#[repr(C)]
struct HhdmResponse {
    revision: u64,
    offset: u64,
}

#[repr(C, align(8))]
struct HhdmRequest {
    id: [u64; 4],
    revision: u64,
    response: *mut HhdmResponse,
}

#[used]
#[link_section = ".limine_requests"]
static mut HHDM_REQUEST: HhdmRequest = HhdmRequest {
    id: HHDM_REQUEST_ID,
    revision: 0,
    response: core::ptr::null_mut(),
};

static mut HHDM_OFFSET: u64 = 0;
static mut HHDM_READY: bool = false;

pub fn init() -> bool {
    unsafe {
        let response = core::ptr::addr_of!(HHDM_REQUEST.response).read();

        if response.is_null() {
            kprintln!("[HHDM] ERROR: No Limine HHDM response.");
            return false;
        }

        let offset = (*response).offset;

        if offset == 0 || offset & 0xfff != 0 {
            kprintln!("[HHDM] ERROR: Invalid direct-map offset.");
            return false;
        }

        core::ptr::addr_of_mut!(HHDM_OFFSET).write(offset);
        core::ptr::addr_of_mut!(HHDM_READY).write(true);

        kprintln!("[HHDM] Response revision: {}", (*response).revision);
        kprintln!("[HHDM] Direct-map offset: {:#018x}", offset);
        kprintln!("[HHDM] Physical address translation ready.");

        true
    }
}

pub fn offset() -> Option<u64> {
    unsafe {
        if !core::ptr::addr_of!(HHDM_READY).read() {
            return None;
        }

        Some(core::ptr::addr_of!(HHDM_OFFSET).read())
    }
}

/// Converts a physical address to its HHDM virtual address.
///
/// The caller must ensure that the physical address belongs to
/// a region actually mapped by the bootloader's direct map.
pub fn phys_to_virt(physical: u64) -> Option<*mut u8> {
    let offset = offset()?;
    let virtual_address = physical.checked_add(offset)?;

    Some(virtual_address as *mut u8)
}
