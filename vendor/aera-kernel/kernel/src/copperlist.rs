//! CopperList: Aera's fixed-capacity, vendor-neutral command-list core.
//!
//! No heap allocation, std, C bindings, or GPU-vendor dependencies.

/// Maximum commands in one CopperList.
pub const MAX_COMMANDS: usize = 64;

/// Opaque reference to a TheLevel-managed buffer.
///
/// This is not a physical address or virtual address.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BufferHandle(u64);

impl BufferHandle {
    pub const fn new(value: u64) -> Option<Self> {
        if value == 0 {
            None
        } else {
            Some(Self(value))
        }
    }

    pub const fn raw(self) -> u64 {
        self.0
    }
}

/// Commands understood by the vendor-neutral CopperList core.
///
/// `Nop` is an internal empty-slot value. CopperList never submits
/// unused slots to a backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    Nop,
    Fill {
        destination: BufferHandle,
        offset: u64,
        length: u64,
        value: u32,
    },
    Copy {
        source: BufferHandle,
        destination: BufferHandle,
        source_offset: u64,
        destination_offset: u64,
        length: u64,
    },
    Present {
        source: BufferHandle,
        width: u32,
        height: u32,
        pitch: u32,
    },
    PresentSurface {
        backing: BufferHandle,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ListError {
    Full,
    InvalidRange,
    InvalidDimensions,
    InvalidPitch,
}

/// Backend submission errors are kept independent of hardware vendors.
pub trait Backend {
    type Error;
    type Fence: Copy;

    /// Submit the entire command slice as one batch.
    ///
    /// The backend must validate buffer handles, permissions, and
    /// device-specific constraints before executing commands.
    fn submit_batch(&mut self, commands: &[Command]) -> Result<Self::Fence, Self::Error>;

    /// Wait for completion of a previously submitted batch.
    fn wait(&mut self, fence: Self::Fence) -> Result<(), Self::Error>;
}

/// A fixed-capacity CopperList.
pub struct CopperList {
    commands: [Command; MAX_COMMANDS],
    count: usize,
}

impl CopperList {
    pub const fn new() -> Self {
        Self {
            commands: [Command::Nop; MAX_COMMANDS],
            count: 0,
        }
    }

    pub const fn len(&self) -> usize {
        self.count
    }

    pub const fn is_full(&self) -> bool {
        self.count == MAX_COMMANDS
    }

    /// Append an explicit no-op. Useful for stable user command streams and
    /// batch-order tests; it still consumes one command slot.
    pub fn nop(&mut self) -> Result<(), ListError> {
        self.push(Command::Nop)
    }

    fn push(&mut self, command: Command) -> Result<(), ListError> {
        if self.count == MAX_COMMANDS {
            return Err(ListError::Full);
        }

        self.commands[self.count] = command;
        self.count += 1;
        Ok(())
    }

    /// Fill a range of a destination buffer with a 32-bit value.
    pub fn fill(
        &mut self,
        destination: BufferHandle,
        offset: u64,
        length: u64,
        value: u32,
    ) -> Result<(), ListError> {
        if length == 0 || offset.checked_add(length).is_none() {
            return Err(ListError::InvalidRange);
        }

        self.push(Command::Fill {
            destination,
            offset,
            length,
            value,
        })
    }

    /// Copy a byte range between two buffers.
    pub fn copy(
        &mut self,
        source: BufferHandle,
        destination: BufferHandle,
        source_offset: u64,
        destination_offset: u64,
        length: u64,
    ) -> Result<(), ListError> {
        if length == 0
            || source_offset.checked_add(length).is_none()
            || destination_offset.checked_add(length).is_none()
        {
            return Err(ListError::InvalidRange);
        }

        self.push(Command::Copy {
            source,
            destination,
            source_offset,
            destination_offset,
            length,
        })
    }

    /// Request presentation of a buffer with a 32-bit pixel format.
    ///
    /// This describes the operation; the backend decides how the
    /// device performs it.
    pub fn present(
        &mut self,
        source: BufferHandle,
        width: u32,
        height: u32,
        pitch: u32,
    ) -> Result<(), ListError> {
        if width == 0 || height == 0 {
            return Err(ListError::InvalidDimensions);
        }

        let minimum_pitch = width.checked_mul(4).ok_or(ListError::InvalidDimensions)?;

        if pitch < minimum_pitch {
            return Err(ListError::InvalidPitch);
        }

        self.push(Command::Present {
            source,
            width,
            height,
            pitch,
        })
    }

    /// Present a kernel-created, process-owned GPU surface. The supplied
    /// handle is the opaque TheLevel backing handle, not a device resource ID.
    pub fn present_surface(&mut self, backing: BufferHandle) -> Result<(), ListError> {
        self.push(Command::PresentSurface { backing })
    }

    /// Submit all recorded commands in exactly one backend batch call.
    pub fn submit<B: Backend>(&self, backend: &mut B) -> Result<B::Fence, SubmitError<B::Error>> {
        if self.count == 0 {
            return Err(SubmitError::Empty);
        }

        backend
            .submit_batch(&self.commands[..self.count])
            .map_err(SubmitError::Backend)
    }

    /// Wait for a submitted batch to complete.
    pub fn wait<B: Backend>(backend: &mut B, fence: B::Fence) -> Result<(), B::Error> {
        backend.wait(fence)
    }
}

impl Default for CopperList {
    fn default() -> Self {
        Self::new()
    }
}

pub enum SubmitError<E> {
    Empty,
    Backend(E),
}

// -------------------------------------------------------------------------
// Bare-metal test harness
// -------------------------------------------------------------------------

struct TestBackend {
    submissions: usize,
    submitted_commands: usize,
    waits: usize,
}

impl Backend for TestBackend {
    type Error = ();
    type Fence = u64;

    fn submit_batch(&mut self, commands: &[Command]) -> Result<Self::Fence, Self::Error> {
        self.submissions += 1;
        self.submitted_commands = commands.len();
        Ok(0xC0FF_EE)
    }

    fn wait(&mut self, fence: Self::Fence) -> Result<(), Self::Error> {
        if fence != 0xC0FF_EE {
            return Err(());
        }

        self.waits += 1;
        Ok(())
    }
}

/// Exercise command validation, capacity, batching, and completion.
pub fn test() -> Result<(), &'static str> {
    let source = BufferHandle::new(1).ok_or("CopperList rejected a valid source handle")?;
    let destination =
        BufferHandle::new(2).ok_or("CopperList rejected a valid destination handle")?;

    if BufferHandle::new(0).is_some() {
        return Err("CopperList accepted the reserved zero handle");
    }

    // Reject zero-length and overflowing ranges.
    let mut invalid = CopperList::new();

    if invalid.fill(destination, 0, 0, 0).is_ok() {
        return Err("CopperList accepted a zero-length fill");
    }

    if invalid.fill(destination, u64::MAX, 2, 0).is_ok() {
        return Err("CopperList accepted an overflowing fill range");
    }

    if invalid.copy(source, destination, 0, 0, 0).is_ok() {
        return Err("CopperList accepted a zero-length copy");
    }

    if invalid.copy(source, destination, u64::MAX, 0, 2).is_ok() {
        return Err("CopperList accepted an overflowing copy range");
    }

    // Reject invalid presentation dimensions and pitch.
    if invalid.present(source, 0, 480, 1920).is_ok() {
        return Err("CopperList accepted zero presentation width");
    }

    if invalid.present(source, 640, 480, 100).is_ok() {
        return Err("CopperList accepted an undersized presentation pitch");
    }

    // Verify the fixed command capacity.
    let mut full = CopperList::new();

    for _ in 0..MAX_COMMANDS {
        full.fill(destination, 0, 4, 0)
            .map_err(|_| "CopperList filled before reaching capacity")?;
    }

    if !full.is_full() || full.len() != MAX_COMMANDS {
        return Err("CopperList capacity accounting failed");
    }

    if full.fill(destination, 0, 4, 0) != Err(ListError::Full) {
        return Err("CopperList accepted a command beyond capacity");
    }

    // Build a valid list and verify exactly one batch submission.
    let mut list = CopperList::new();
    list.nop().map_err(|_| "CopperList Nop insertion failed")?;

    list.fill(destination, 0, 4096, 0x1122_3344)
        .map_err(|_| "CopperList fill insertion failed")?;

    list.copy(source, destination, 0, 4096, 1024)
        .map_err(|_| "CopperList copy insertion failed")?;

    list.present(source, 640, 480, 2560)
        .map_err(|_| "CopperList presentation insertion failed")?;

    let mut backend = TestBackend {
        submissions: 0,
        submitted_commands: 0,
        waits: 0,
    };

    let empty = CopperList::new();
    if !matches!(empty.submit(&mut backend), Err(SubmitError::Empty)) {
        return Err("CopperList accepted an empty command list");
    }

    let fence = list
        .submit(&mut backend)
        .map_err(|_| "CopperList batch submission failed")?;

    if backend.submissions != 1 || backend.submitted_commands != 4 {
        return Err("CopperList did not submit exactly one four-command batch");
    }

    CopperList::wait(&mut backend, fence).map_err(|_| "CopperList completion wait failed")?;

    if backend.waits != 1 {
        return Err("CopperList completion was not verified");
    }

    Ok(())
}
