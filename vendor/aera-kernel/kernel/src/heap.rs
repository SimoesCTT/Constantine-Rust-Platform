use core::alloc::{GlobalAlloc, Layout};
use core::sync::atomic::{AtomicUsize, Ordering};

const HEAP_SIZE: usize = 4 * 1024 * 1024; // 4 MiB

#[repr(align(4096))]
struct Heap {
    memory: [u8; HEAP_SIZE],
}

static mut HEAP: Heap = Heap { memory: [0; HEAP_SIZE] };
static HEAP_NEXT: AtomicUsize = AtomicUsize::new(0);

pub struct BumpAllocator;

unsafe impl GlobalAlloc for BumpAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let mut current = HEAP_NEXT.load(Ordering::Relaxed);
        loop {
            let align = layout.align();
            let aligned = (current + align - 1) & !(align - 1);
            let new_next = aligned + layout.size();
            if new_next > HEAP_SIZE {
                return core::ptr::null_mut(); // Out of memory
            }
            match HEAP_NEXT.compare_exchange_weak(
                current, new_next, Ordering::SeqCst, Ordering::Relaxed
            ) {
                Ok(_) => {
                    return unsafe { (core::ptr::addr_of_mut!(HEAP.memory) as *mut u8).add(aligned) };
                }
                Err(actual) => current = actual,
            }
        }
    }

    unsafe fn dealloc(&self, _ptr: *mut u8, _layout: Layout) {
        // Bump allocator: deallocation is a no-op
    }
}

#[global_allocator]
static ALLOCATOR: BumpAllocator = BumpAllocator;
