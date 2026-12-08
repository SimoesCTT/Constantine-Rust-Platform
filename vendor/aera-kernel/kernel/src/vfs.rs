pub const MAX_NAME_BYTES: usize = 765;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)] // Includes write-capable filesystem outcomes for the planned VFS service layer.
pub enum FsError {
    InvalidPath,
    NotFound,
    NotDirectory,
    IsDirectory,
    ReadOnly,
    OutOfSpace,
    CorruptFilesystem,
    Unsupported,
    IoError,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    File,
    Directory,
}

#[derive(Clone, Copy, Debug)]
pub struct Metadata {
    pub kind: NodeKind,
    pub size: u64,
    pub read_only: bool,
}

#[derive(Clone, Copy)]
pub struct DirectoryEntry {
    pub name: [u8; MAX_NAME_BYTES],
    pub name_len: u16,
    pub kind: NodeKind,
    pub size: u64,
}

impl DirectoryEntry {
    pub const fn empty() -> Self {
        Self {
            name: [0; MAX_NAME_BYTES],
            name_len: 0,
            kind: NodeKind::File,
            size: 0,
        }
    }

    pub fn name(&self) -> &[u8] {
        &self.name[..self.name_len as usize]
    }
}

/// Common interface implemented by native Aera filesystem drivers.
///
/// Paths are UTF-8, slash-separated, and relative to the mounted volume.
/// Operations use caller-provided buffers; no heap allocation is required.
#[allow(dead_code)] // Common read/write/flush interface; currently only read paths are mounted at boot.
pub trait FileSystem {
    fn filesystem_type(&self) -> &'static str;

    fn stat(&mut self, path: &str, metadata: &mut Metadata) -> Result<(), FsError>;

    fn read(&mut self, path: &str, offset: u64, buffer: &mut [u8]) -> Result<usize, FsError>;

    /// Returns false when the requested directory index is past its end.
    fn read_dir(
        &mut self,
        path: &str,
        index: u32,
        entry: &mut DirectoryEntry,
    ) -> Result<bool, FsError>;

    /// Drivers override this only when they implement safe write support.
    fn write(&mut self, _path: &str, _offset: u64, _data: &[u8]) -> Result<usize, FsError> {
        Err(FsError::ReadOnly)
    }

    fn flush(&mut self) -> Result<(), FsError> {
        Ok(())
    }
}
