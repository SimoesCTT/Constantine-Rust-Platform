//! TheLevel: Aera's native CPU/GPU shared-buffer ownership core.
//!
//! This module is no_std and uses only the Rust core library.
//! Physical allocation and hardware-specific GPU backends are separate
//! responsibilities.

use core::marker::PhantomData;

/// The CPU currently owns the right to access the buffer.
pub struct CpuState;

/// A device may own or access the buffer. CPU access is unavailable.
pub struct GpuState;

/// Errors detected by the TheLevel buffer core.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BufferError {
    Empty,
}

/// Backend contract for transferring buffer ownership.
///
/// Safety contract for implementations:
/// - `sync_for_device` must not retain access if it returns an error.
/// - `wait_for_device` must not report success until the device has stopped
///   accessing this buffer.
/// - `sync_for_cpu` must complete required device-to-CPU visibility work.
/// - An error must never be interpreted as proof that the device is idle.
pub trait Backend {
    type Error;

    /// Make CPU writes visible to the device before device ownership.
    fn sync_for_device(&mut self, memory: &mut [u8]) -> Result<(), Self::Error>;

    /// Wait until the device has finished accessing this buffer.
    fn wait_for_device(&mut self, memory: &mut [u8]) -> Result<(), Self::Error>;

    /// Make device writes visible to the CPU before CPU ownership.
    fn sync_for_cpu(&mut self, memory: &mut [u8]) -> Result<(), Self::Error>;
}

/// A buffer whose access rights are represented by its state type.
///
/// The backing memory is borrowed, not allocated here. A future Aera
/// memory manager can provide a virtually contiguous CPU mapping backed
/// by physically non-contiguous frames.
#[must_use]
pub struct ChipBuffer<'a, State> {
    memory: &'a mut [u8],
    state: PhantomData<State>,
}

impl<'a> ChipBuffer<'a, CpuState> {
    /// Wrap existing CPU-accessible memory.
    pub fn new(memory: &'a mut [u8]) -> Result<Self, BufferError> {
        if memory.is_empty() {
            return Err(BufferError::Empty);
        }

        Ok(Self {
            memory,
            state: PhantomData,
        })
    }

    /// Access the buffer while CPU-owned.
    pub fn cpu_access(&mut self) -> &mut [u8] {
        self.memory
    }

    /// Read the buffer while CPU-owned.
    pub fn cpu_read(&self) -> &[u8] {
        self.memory
    }

    /// Transfer ownership to the device.
    ///
    /// On failure, the original CPU-owned buffer is returned.
    pub fn sync<B: Backend>(
        self,
        backend: &mut B,
    ) -> Result<ChipBuffer<'a, GpuState>, (Self, B::Error)> {
        if let Err(error) = backend.sync_for_device(self.memory) {
            return Err((self, error));
        }

        Ok(ChipBuffer {
            memory: self.memory,
            state: PhantomData,
        })
    }

    /// Return the underlying memory after CPU ownership is established.
    pub fn into_memory(self) -> &'a mut [u8] {
        self.memory
    }

    pub fn len(&self) -> usize {
        self.memory.len()
    }

    pub fn is_empty(&self) -> bool {
        self.memory.is_empty()
    }
}

impl<'a> ChipBuffer<'a, GpuState> {
    /// Return ownership to the CPU after device completion and synchronization.
    ///
    /// If waiting or synchronization fails, the GPU-owned buffer is returned.
    /// CPU access remains unavailable until a later successful transition.
    pub fn sync_back<B: Backend>(
        self,
        backend: &mut B,
    ) -> Result<ChipBuffer<'a, CpuState>, (Self, B::Error)> {
        if let Err(error) = backend.wait_for_device(self.memory) {
            return Err((self, error));
        }

        if let Err(error) = backend.sync_for_cpu(self.memory) {
            return Err((self, error));
        }

        Ok(ChipBuffer {
            memory: self.memory,
            state: PhantomData,
        })
    }

    /// Buffer length without exposing its contents to the CPU.
    pub fn len(&self) -> usize {
        self.memory.len()
    }

    pub fn is_empty(&self) -> bool {
        self.memory.is_empty()
    }
}

// -------------------------------------------------------------------------
// Bare-metal test harness
// -------------------------------------------------------------------------

struct TestBackend {
    fail_device_sync: bool,
    fail_wait: bool,
    fail_cpu_sync: bool,
}

impl Backend for TestBackend {
    type Error = u8;

    fn sync_for_device(&mut self, _memory: &mut [u8]) -> Result<(), Self::Error> {
        if self.fail_device_sync {
            Err(1)
        } else {
            Ok(())
        }
    }

    fn wait_for_device(&mut self, _memory: &mut [u8]) -> Result<(), Self::Error> {
        if self.fail_wait {
            Err(2)
        } else {
            Ok(())
        }
    }

    fn sync_for_cpu(&mut self, _memory: &mut [u8]) -> Result<(), Self::Error> {
        if self.fail_cpu_sync {
            Err(3)
        } else {
            Ok(())
        }
    }
}

/// Exercise ownership transitions and failure recovery.
pub fn test() -> Result<(), &'static str> {
    let mut storage = [0u8; 32];
    let mut backend = TestBackend {
        fail_device_sync: true,
        fail_wait: false,
        fail_cpu_sync: false,
    };

    let mut cpu = ChipBuffer::<CpuState>::new(&mut storage)
        .map_err(|_| "TheLevel rejected a non-empty test buffer")?;
    if cpu.len() != 32 || cpu.is_empty() {
        return Err("TheLevel CPU buffer length contract failed");
    }

    cpu.cpu_access()[0] = 0xA5;

    // Failed CPU-to-device synchronization must retain CPU ownership.
    let cpu = match cpu.sync(&mut backend) {
        Err((buffer, 1)) => buffer,
        _ => return Err("TheLevel failed to preserve CPU ownership"),
    };

    if cpu.cpu_read()[0] != 0xA5 {
        return Err("TheLevel CPU data changed after failed synchronization");
    }

    // Successful synchronization transfers ownership to the device.
    backend.fail_device_sync = false;

    let gpu = cpu
        .sync(&mut backend)
        .map_err(|_| "TheLevel CPU-to-device transition failed")?;
    if gpu.len() != 32 || gpu.is_empty() {
        return Err("TheLevel GPU buffer length contract failed");
    }

    // Failed completion wait must retain device ownership.
    backend.fail_wait = true;

    let gpu = match gpu.sync_back(&mut backend) {
        Err((buffer, 2)) => buffer,
        _ => return Err("TheLevel released ownership before device completion"),
    };

    // Failed CPU synchronization must also retain device ownership.
    backend.fail_wait = false;
    backend.fail_cpu_sync = true;

    let gpu = match gpu.sync_back(&mut backend) {
        Err((buffer, 3)) => buffer,
        _ => return Err("TheLevel released ownership after failed CPU sync"),
    };

    // Only successful wait and CPU synchronization restore CPU ownership.
    backend.fail_cpu_sync = false;

    let mut cpu = gpu
        .sync_back(&mut backend)
        .map_err(|_| "TheLevel device-to-CPU transition failed")?;

    if cpu.cpu_read()[0] != 0xA5 {
        return Err("TheLevel data was not preserved across ownership transitions");
    }

    cpu.cpu_access()[1] = 0x5A;

    if cpu.cpu_read()[1] != 0x5A {
        return Err("TheLevel CPU write verification failed");
    }
    let memory = cpu.into_memory();
    if memory.len() != 32 || memory[0] != 0xA5 || memory[1] != 0x5A {
        return Err("TheLevel CPU memory return contract failed");
    }

    Ok(())
}
