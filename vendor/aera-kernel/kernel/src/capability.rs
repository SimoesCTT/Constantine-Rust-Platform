//! Kernel-owned, object-bound capability handles.
//!
//! Handles are opaque generation-tagged integers. Every lookup validates the
//! holder PID, object type, object identity, generation, and requested rights.
//! Delegation is attenuating and records the parent handle so revocation can
//! invalidate the complete descendant tree. The fixed table is protected by a
//! ranked IRQ-save lock; no heap allocation is used.

use crate::sync::IrqSpinLock;
use abi::CapRights;

const MAX_CAPABILITIES: usize = 64;
const GRAPHICS_SERVICE_OBJECT: u64 = 0x4752_4150_4849_4353;
/// Kernel-private identity for the aggregate PS/2 keyboard/mouse input stream.
pub const INPUT_DEVICE_OBJECT: u64 = 0x4145_5241_494E_5054;
const CAPABILITY_LOCK_RANK: u16 = 15;

#[repr(u16)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)] // Stable kernel-private object namespace; several classes remain future work after D30-A.
pub enum ObjectType {
    KernelService = 1,
    IpcEndpoint = 2,
    MemoryResource = 3,
    GpuSurface = 4,
    Device = 5,
    Process = 6,
}

#[derive(Clone, Copy)]
struct Entry {
    generation: u32,
    holder_pid: u64,
    object_id: u64,
    object_type: u16,
    rights: u32,
    parent_handle: u64,
    active: bool,
    retired: bool,
}

impl Entry {
    const EMPTY: Self = Self {
        generation: 0,
        holder_pid: 0,
        object_id: 0,
        object_type: 0,
        rights: 0,
        parent_handle: 0,
        active: false,
        retired: false,
    };
}

struct CapabilityTable {
    entries: [Entry; MAX_CAPABILITIES],
}

impl CapabilityTable {
    const fn new() -> Self {
        Self {
            entries: [Entry::EMPTY; MAX_CAPABILITIES],
        }
    }

    fn encode(index: usize, generation: u32) -> u64 {
        ((generation as u64) << 32) | (index as u64 + 1)
    }

    fn next_generation(current: u32) -> Option<u32> {
        current.checked_add(1).filter(|generation| *generation != 0)
    }

    fn decode(handle: u64) -> Option<(usize, u32)> {
        let slot = (handle & 0xffff_ffff) as usize;
        let generation = (handle >> 32) as u32;
        if slot == 0 || slot > MAX_CAPABILITIES || generation == 0 {
            return None;
        }
        Some((slot - 1, generation))
    }

    fn lookup(&self, handle: u64) -> Option<usize> {
        let (index, generation) = Self::decode(handle)?;
        let entry = self.entries[index];
        (entry.active && entry.generation == generation).then_some(index)
    }

    fn allocate(
        &mut self,
        holder_pid: u64,
        object_type: ObjectType,
        object_id: u64,
        rights: CapRights,
        parent_handle: u64,
    ) -> Result<u64, &'static str> {
        if holder_pid == 0
            || object_id == 0
            || rights.is_empty()
            || (rights.bits() & !CapRights::all().bits()) != 0
        {
            return Err("Invalid capability holder, object, or rights");
        }

        for index in 0..MAX_CAPABILITIES {
            let entry = self.entries[index];
            if entry.active || entry.retired {
                continue;
            }
            let Some(generation) = Self::next_generation(entry.generation) else {
                self.entries[index].retired = true;
                continue;
            };
            self.entries[index] = Entry {
                generation,
                holder_pid,
                object_id,
                object_type: object_type as u16,
                rights: rights.bits(),
                parent_handle,
                active: true,
                retired: false,
            };
            return Ok(Self::encode(index, generation));
        }
        Err("Capability table is full")
    }

    fn revoke_tree(&mut self, root_handle: u64) -> usize {
        if self.lookup(root_handle).is_none() {
            return 0;
        }
        let mut pending = [0u64; MAX_CAPABILITIES];
        let mut read = 0usize;
        let mut write = 1usize;
        pending[0] = root_handle;
        let mut revoked = 0usize;

        while read < write {
            let parent = pending[read];
            read += 1;
            let Some(index) = self.lookup(parent) else {
                continue;
            };
            let generation = self.entries[index].generation;
            let retired = self.entries[index].retired;
            self.entries[index] = Entry {
                generation,
                retired,
                ..Entry::EMPTY
            };
            revoked += 1;

            for child_index in 0..MAX_CAPABILITIES {
                let child = self.entries[child_index];
                if child.active && child.parent_handle == parent && write < MAX_CAPABILITIES {
                    pending[write] = Self::encode(child_index, child.generation);
                    write += 1;
                }
            }
        }
        revoked
    }
}

static TABLE: IrqSpinLock<CapabilityTable> =
    IrqSpinLock::new(CapabilityTable::new(), CAPABILITY_LOCK_RANK);

/// Issue a kernel-authorized capability for a specific object.
pub fn grant_object(
    holder_pid: u64,
    object_type: ObjectType,
    object_id: u64,
    rights: CapRights,
) -> Result<u64, &'static str> {
    let mut table = TABLE.lock_irqsave()?;
    table.allocate(holder_pid, object_type, object_id, rights, 0)
}

/// Preserve the existing implicit graphics-service grant while making its
/// target object explicit inside the kernel.
pub fn grant(owner_pid: u64, rights: CapRights) -> Result<u64, &'static str> {
    grant_object(
        owner_pid,
        ObjectType::KernelService,
        GRAPHICS_SERVICE_OBJECT,
        rights,
    )
}

/// Issue the aggregate PS/2 input-read authority to the designated broker PID.
/// The handle is holder-bound and grants no device programming or write rights.
pub fn grant_input_reader(holder_pid: u64) -> Result<u64, &'static str> {
    grant_object(
        holder_pid,
        ObjectType::Device,
        INPUT_DEVICE_OBJECT,
        CapRights::READ,
    )
}

/// Validate all authority dimensions for one object operation.
pub fn validate(
    holder_pid: u64,
    handle: u64,
    object_type: ObjectType,
    object_id: u64,
    required: CapRights,
) -> bool {
    if holder_pid == 0 || object_id == 0 || required.is_empty() {
        return false;
    }
    let Ok(table) = TABLE.lock_irqsave() else {
        return false;
    };
    let Some(index) = table.lookup(handle) else {
        return false;
    };
    let entry = table.entries[index];
    entry.holder_pid == holder_pid
        && entry.object_type == object_type as u16
        && entry.object_id == object_id
        && (entry.rights & required.bits()) == required.bits()
}

/// Execute a short object operation while the capability table remains
/// locked, making authorization atomic with the operation's higher-rank lock.
/// Callers may acquire locks ranked above the capability table (rank 15), but
/// must not sleep, schedule, or acquire a lower/equal-ranked lock in `operation`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValidationError {
    InvalidHandle,
    PermissionDenied,
    LockFailure,
}

pub fn with_validated<R>(
    holder_pid: u64,
    handle: u64,
    object_type: ObjectType,
    required: CapRights,
    operation: impl FnOnce(u64) -> R,
) -> Result<R, ValidationError> {
    if holder_pid == 0 || required.is_empty() {
        return Err(ValidationError::InvalidHandle);
    }
    let table = TABLE
        .lock_irqsave()
        .map_err(|_| ValidationError::LockFailure)?;
    let index = table.lookup(handle).ok_or(ValidationError::InvalidHandle)?;
    let entry = table.entries[index];
    if entry.holder_pid != holder_pid || entry.object_type != object_type as u16 {
        return Err(ValidationError::InvalidHandle);
    }
    if (entry.rights & required.bits()) != required.bits() {
        return Err(ValidationError::PermissionDenied);
    }
    Ok(operation(entry.object_id))
}

/// Resolve the kernel object identity behind a holder-owned capability.
/// The returned identity is kernel-internal and must never be copied to Ring-3.
pub fn object_identity(holder_pid: u64, handle: u64, object_type: ObjectType) -> Option<u64> {
    if holder_pid == 0 {
        return None;
    }
    let table = TABLE.lock_irqsave().ok()?;
    let index = table.lookup(handle)?;
    let entry = table.entries[index];
    (entry.holder_pid == holder_pid && entry.object_type == object_type as u16)
        .then_some(entry.object_id)
}

/// Delegate a subset of an existing capability to another process.
/// The new handle is bound to the recipient and retains the exact same object.
pub fn delegate(
    delegator_pid: u64,
    source_handle: u64,
    recipient_pid: u64,
    delegated_rights: CapRights,
) -> Result<u64, &'static str> {
    if recipient_pid == 0 || delegated_rights.is_empty() {
        return Err("Invalid delegation recipient or rights");
    }
    let mut table = TABLE.lock_irqsave()?;
    let source_index = table
        .lookup(source_handle)
        .ok_or("Stale capability handle")?;
    let source = table.entries[source_index];
    if source.holder_pid != delegator_pid {
        return Err("Capability is not held by delegator");
    }
    if (source.rights & CapRights::GRANT.bits()) == 0 {
        return Err("Delegator lacks GRANT right");
    }
    if (delegated_rights.bits() & !source.rights) != 0 {
        return Err("Delegation would amplify rights");
    }
    let object_type = match source.object_type {
        1 => ObjectType::KernelService,
        2 => ObjectType::IpcEndpoint,
        3 => ObjectType::MemoryResource,
        4 => ObjectType::GpuSurface,
        5 => ObjectType::Device,
        6 => ObjectType::Process,
        _ => return Err("Capability object type is invalid"),
    };
    table.allocate(
        recipient_pid,
        object_type,
        source.object_id,
        delegated_rights,
        source_handle,
    )
}

/// Run an object-close operation and revoke its capability tree while the
/// capability table remains locked. The callback may acquire a higher-ranked
/// object lock; it must not call back into the capability subsystem. A failed
/// callback leaves the capability tree untouched.
pub fn revoke_with<R, E>(
    holder_pid: u64,
    handle: u64,
    object_type: ObjectType,
    operation: impl FnOnce(u64) -> Result<R, E>,
) -> Result<Result<(usize, R), E>, ValidationError> {
    if holder_pid == 0 {
        return Err(ValidationError::InvalidHandle);
    }
    let mut table = TABLE
        .lock_irqsave()
        .map_err(|_| ValidationError::LockFailure)?;
    let index = table.lookup(handle).ok_or(ValidationError::InvalidHandle)?;
    let entry = table.entries[index];
    if entry.holder_pid != holder_pid || entry.object_type != object_type as u16 {
        return Err(ValidationError::InvalidHandle);
    }
    if (entry.rights & CapRights::GRANT.bits()) == 0 {
        return Err(ValidationError::PermissionDenied);
    }
    let value = match operation(entry.object_id) {
        Ok(value) => value,
        Err(error) => return Ok(Err(error)),
    };
    let revoked = table.revoke_tree(handle);
    Ok(Ok((revoked, value)))
}

/// Revoke a capability and all handles delegated from it. The caller must
/// hold the source capability and possess GRANT authority on that capability.
pub fn revoke(holder_pid: u64, handle: u64) -> Result<usize, &'static str> {
    let mut table = TABLE.lock_irqsave()?;
    let index = table.lookup(handle).ok_or("Stale capability handle")?;
    let entry = table.entries[index];
    if entry.holder_pid != holder_pid {
        return Err("Capability is not held by revoker");
    }
    if (entry.rights & CapRights::GRANT.bits()) == 0 {
        return Err("Revoker lacks GRANT right");
    }
    Ok(table.revoke_tree(handle))
}

/// Revoke all capabilities held by a process and all delegated descendants.
pub fn revoke_owner(owner_pid: u64) -> usize {
    if owner_pid == 0 {
        return 0;
    }
    let Ok(mut table) = TABLE.lock_irqsave() else {
        return 0;
    };
    let mut total = 0usize;
    for index in 0..MAX_CAPABILITIES {
        let entry = table.entries[index];
        if entry.active && entry.holder_pid == owner_pid {
            let handle = CapabilityTable::encode(index, entry.generation);
            total += table.revoke_tree(handle);
        }
    }
    total
}

/// Check whether a process holds the legacy kernel graphics-service right.
pub fn allows(owner_pid: u64, required: CapRights) -> bool {
    if owner_pid == 0 || required.is_empty() {
        return false;
    }
    let Ok(table) = TABLE.lock_irqsave() else {
        return false;
    };
    (0..MAX_CAPABILITIES).any(|index| {
        let entry = table.entries[index];
        entry.active
            && entry.holder_pid == owner_pid
            && entry.object_type == ObjectType::KernelService as u16
            && entry.object_id == GRAPHICS_SERVICE_OBJECT
            && (entry.rights & required.bits()) == required.bits()
    })
}

/// Boot-time contract tests for object binding, delegation attenuation,
/// descendant revocation, holder isolation, stale handles, and slot reuse.
pub fn self_test() -> Result<(), &'static str> {
    const PID_A: u64 = u64::MAX - 0xAEEA;
    const PID_B: u64 = u64::MAX - 0xAEEB;
    const PID_C: u64 = u64::MAX - 0xAEEC;
    const OBJECT_A: u64 = 0xAE_A0_0001;
    const OBJECT_B: u64 = 0xAE_A0_0002;

    if grant_object(0, ObjectType::IpcEndpoint, OBJECT_A, CapRights::READ).is_ok()
        || grant_object(PID_A, ObjectType::IpcEndpoint, OBJECT_A, CapRights::empty()).is_ok()
        || grant_object(
            PID_A,
            ObjectType::IpcEndpoint,
            OBJECT_A,
            CapRights::from_bits_retain(1 << 31),
        )
        .is_ok()
        || CapabilityTable::next_generation(0) != Some(1)
        || CapabilityTable::next_generation(u32::MAX).is_some()
    {
        return Err("Invalid capability grants were accepted");
    }

    let root = grant_object(
        PID_A,
        ObjectType::IpcEndpoint,
        OBJECT_A,
        CapRights::READ | CapRights::WRITE | CapRights::GRANT,
    )?;
    if !validate(
        PID_A,
        root,
        ObjectType::IpcEndpoint,
        OBJECT_A,
        CapRights::READ,
    ) || validate(
        PID_B,
        root,
        ObjectType::IpcEndpoint,
        OBJECT_A,
        CapRights::READ,
    ) || validate(
        PID_A,
        root,
        ObjectType::MemoryResource,
        OBJECT_A,
        CapRights::READ,
    ) || validate(
        PID_A,
        root,
        ObjectType::IpcEndpoint,
        OBJECT_B,
        CapRights::READ,
    ) || validate(
        PID_A,
        root,
        ObjectType::IpcEndpoint,
        OBJECT_A,
        CapRights::EXECUTE,
    ) {
        let _ = revoke_owner(PID_A);
        return Err("Capability holder/object/type/rights validation failed");
    }

    let child = delegate(PID_A, root, PID_B, CapRights::READ)?;
    if !validate(
        PID_B,
        child,
        ObjectType::IpcEndpoint,
        OBJECT_A,
        CapRights::READ,
    ) || validate(
        PID_B,
        child,
        ObjectType::IpcEndpoint,
        OBJECT_A,
        CapRights::WRITE,
    ) || delegate(PID_B, child, PID_C, CapRights::READ).is_ok()
        || delegate(PID_A, root, PID_C, CapRights::EXECUTE).is_ok()
    {
        let _ = revoke_owner(PID_A);
        return Err("Capability delegation attenuation test failed");
    }

    let grandchild = delegate(PID_A, root, PID_C, CapRights::READ)?;
    if !validate(
        PID_C,
        grandchild,
        ObjectType::IpcEndpoint,
        OBJECT_A,
        CapRights::READ,
    ) {
        let _ = revoke_owner(PID_A);
        return Err("Capability descendant grant failed");
    }

    if revoke(PID_B, root).is_ok()
        || revoke(PID_A, root)? != 3
        || validate(
            PID_A,
            root,
            ObjectType::IpcEndpoint,
            OBJECT_A,
            CapRights::READ,
        )
        || validate(
            PID_B,
            child,
            ObjectType::IpcEndpoint,
            OBJECT_A,
            CapRights::READ,
        )
        || validate(
            PID_C,
            grandchild,
            ObjectType::IpcEndpoint,
            OBJECT_A,
            CapRights::READ,
        )
    {
        let _ = revoke_owner(PID_A);
        let _ = revoke_owner(PID_B);
        let _ = revoke_owner(PID_C);
        return Err("Capability tree revocation failed");
    }

    let replacement = grant_object(PID_B, ObjectType::IpcEndpoint, OBJECT_A, CapRights::READ)?;
    if replacement == root
        || validate(
            PID_B,
            root,
            ObjectType::IpcEndpoint,
            OBJECT_A,
            CapRights::READ,
        )
        || !validate(
            PID_B,
            replacement,
            ObjectType::IpcEndpoint,
            OBJECT_A,
            CapRights::READ,
        )
    {
        let _ = revoke_owner(PID_B);
        return Err("Capability stale-handle/slot-reuse test failed");
    }

    if revoke_owner(PID_B) != 1 {
        return Err("Capability owner-exit cleanup test failed");
    }
    Ok(())
}
