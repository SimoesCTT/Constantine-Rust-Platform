#![no_std]

use thelevel::ChipBuffer;

#[repr(C)]
pub struct LimineFramebufferResponse {
    pub revision: u64,
    pub framebuffer_count: u64,
    pub framebuffers: *const *const LimineFramebuffer,
}

#[repr(C)]
pub struct LimineFramebuffer {
    pub address: *mut u8,
    pub width: u64,
    pub height: u64,
    pub pitch: u64,
    pub bpp: u16,
    pub memory_model: u8,
    pub red_mask_size: u8,
    pub red_mask_shift: u8,
    pub green_mask_size: u8,
    pub green_mask_shift: u8,
    pub blue_mask_size: u8,
    pub blue_mask_shift: u8,
    _reserved: [u8; 7],
}

static mut FRAMEBUFFER: Option<&'static LimineFramebuffer> = None;

pub unsafe fn init(response: &LimineFramebufferResponse) {
    if response.framebuffer_count > 0 {
        FRAMEBUFFER = Some(&**response.framebuffers);
    }
}

pub fn get() -> Option<&'static LimineFramebuffer> {
    unsafe { FRAMEBUFFER }
}

pub fn draw_pixel(fb: &LimineFramebuffer, x: usize, y: usize, color: u32) {
    if x >= fb.width as usize || y >= fb.height as usize {
        return;
    }
    let pixel_offset = y * (fb.pitch as usize / 4) + x;
    unsafe {
        let ptr = fb.address as *mut u32;
        *ptr.add(pixel_offset) = color;
    }
}

pub fn draw_rect(fb: &LimineFramebuffer, x: usize, y: usize, w: usize, h: usize, color: u32) {
    for dy in 0..h {
        for dx in 0..w {
            draw_pixel(fb, x + dx, y + dy, color);
        }
    }
}
