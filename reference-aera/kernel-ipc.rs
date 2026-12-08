//! Kernel-owned, capability-protected IPC endpoints with bounded FIFO queues
//! and fixed-capacity receiver wait lists. Messages are copied into fixed
//! kernel storage; no user pointer or caller-supplied sender identity is kept.
//! Ring-3 blocking receive is coordinated with the BSP-only process scheduler.

use crate::{
    capability::{self, ObjectType},
    sync::IrqSpinLock,
};
use abi::{CapRights, IpcType};
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};

pub const ENDPOINT_CAPACITY: usize = 16;
pub const MAX_ENDPOINTS: usize = 16;
pub const MAX_ENDPOINT_WAITERS: usize = 8;
const MAX_PENDING_WAKEUPS: usize = 32;
const ENDPOINT_LOCK_RANK: u16 = 16;
const OBJECT_ID_PREFIX: u64 = 0x4950_4300_0000_0000;

static NEXT_OBJECT_ID: AtomicU64 = AtomicU64::new(1);
// Monotonic subscription identity prevents a stale fan-out snapshot from
// updating or tearing down a later registration that reuses the same PID.
static NEXT_INPUT_SUBSCRIPTION: AtomicU64 = AtomicU64::new(1);

// Deterministic QEMU regression hook. It is armed only by the in-kernel
// Ring-3 test harness and publishes a message only after the receiver is
// actually registered as blocked on the endpoint.
static TEST_WAKE_ARMED: AtomicBool = AtomicBool::new(false);
static TEST_WAKE_PID: AtomicU64 = AtomicU64::new(0);
static TEST_WAKE_HANDLE: AtomicU64 = AtomicU64::new(0);
const TEST_WAKE_ARG0: u64 = 0xD34A_11CE_55AA_7788;
const TEST_WAKE_ARG1: u64 = 0xD34B_22DF_66BB_8899;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IpcError {
    InvalidProcess,
    InvalidHandle,
    PermissionDenied,
    InvalidMessageType,
    QueueFull,
    EndpointClosed,
    TableFull,
    LockFailure,
    WaitQueueFull,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReceivedMessage {
    /// Sender identity is stamped by the kernel from the current process.
    pub sender_pid: u64,
    pub message_type: IpcType,
    pub arg0: u64,
    pub arg1: u64,
    pub arg2: u64,
}

#[derive(Clone, Copy)]
struct QueueSlot {
    message: ReceivedMessage,
    occupied: bool,
}

impl QueueSlot {
    const EMPTY: Self = Self {
        message: ReceivedMessage {
            sender_pid: 0,
            message_type: IpcType::Notify,
            arg0: 0,
            arg1: 0,
            arg2: 0,
        },
        occupied: false,
    };
}

#[derive(Clone, Copy)]
struct Endpoint {
    object_id: u64,
    owner_pid: u64,
    head: usize,
    len: usize,
    active: bool,
    queue: [QueueSlot; ENDPOINT_CAPACITY],
    waiters: [u64; MAX_ENDPOINT_WAITERS],
    waiter_len: usize,
}

impl Endpoint {
    const EMPTY: Self = Self {
        object_id: 0,
        owner_pid: 0,
        head: 0,
        len: 0,
        active: false,
        queue: [QueueSlot::EMPTY; ENDPOINT_CAPACITY],
        waiters: [0; MAX_ENDPOINT_WAITERS],
        waiter_len: 0,
    };

    fn push(&mut self, message: ReceivedMessage) -> Result<(), IpcError> {
        if self.len == ENDPOINT_CAPACITY {
            return Err(IpcError::QueueFull);
        }
        let tail = (self.head + self.len) % ENDPOINT_CAPACITY;
        if self.queue[tail].occupied {
            return Err(IpcError::LockFailure);
        }
        self.queue[tail] = QueueSlot {
            message,
            occupied: true,
        };
        self.len += 1;
        Ok(())
    }

    fn pop(&mut self) -> Option<ReceivedMessage> {
        if self.len == 0 {
            return None;
        }
        let slot = self.queue[self.head];
        if !slot.occupied {
            return None;
        }
        self.queue[self.head] = QueueSlot::EMPTY;
        self.head = (self.head + 1) % ENDPOINT_CAPACITY;
        self.len -= 1;
        Some(slot.message)
    }

    fn add_waiter(&mut self, pid: u64) -> Result<(), IpcError> {
        if self.waiters[..self.waiter_len].contains(&pid) {
            return Ok(());
        }
        if self.waiter_len == MAX_ENDPOINT_WAITERS {
            return Err(IpcError::WaitQueueFull);
        }
        self.waiters[self.waiter_len] = pid;
        self.waiter_len += 1;
        Ok(())
    }

    fn pop_waiter(&mut self) -> Option<u64> {
        if self.waiter_len == 0 {
            return None;
        }
        let pid = self.waiters[0];
        for index in 1..self.waiter_len {
            self.waiters[index - 1] = self.waiters[index];
        }
        self.waiter_len -= 1;
        self.waiters[self.waiter_len] = 0;
        Some(pid)
    }

    fn remove_waiter(&mut self, pid: u64) {
        if let Some(index) = self.waiters[..self.waiter_len]
            .iter()
            .position(|entry| *entry == pid)
        {
            for cursor in index + 1..self.waiter_len {
                self.waiters[cursor - 1] = self.waiters[cursor];
            }
            self.waiter_len -= 1;
            self.waiters[self.waiter_len] = 0;
        }
    }

    fn clear(&mut self) {
        self.queue = [QueueSlot::EMPTY; ENDPOINT_CAPACITY];
        self.head = 0;
        self.len = 0;
        self.waiters = [0; MAX_ENDPOINT_WAITERS];
        self.waiter_len = 0;
    }
}

#[derive(Clone, Copy)]
struct PendingWakeup {
    pid: u64,
    object_id: u64,
}

impl PendingWakeup {
    const EMPTY: Self = Self {
        pid: 0,
        object_id: 0,
    };
}

struct EndpointTable {
    entries: [Endpoint; MAX_ENDPOINTS],
    pending_wakeups: [PendingWakeup; MAX_PENDING_WAKEUPS],
    pending_len: usize,
}

impl EndpointTable {
    const fn new() -> Self {
        Self {
            entries: [Endpoint::EMPTY; MAX_ENDPOINTS],
            pending_wakeups: [PendingWakeup::EMPTY; MAX_PENDING_WAKEUPS],
            pending_len: 0,
        }
    }

    fn queue_wakeup(&mut self, pid: u64, object_id: u64) -> Result<(), IpcError> {
        if pid == 0 {
            return Ok(());
        }
        if self.pending_wakeups[..self.pending_len]
            .iter()
            .any(|entry| entry.pid == pid && entry.object_id == object_id)
        {
            return Ok(());
        }
        if self.pending_len == MAX_PENDING_WAKEUPS {
            return Err(IpcError::LockFailure);
        }
        self.pending_wakeups[self.pending_len] = PendingWakeup { pid, object_id };
        self.pending_len += 1;
        Ok(())
    }

    fn take_wakeup(&mut self) -> Option<PendingWakeup> {
        if self.pending_len == 0 {
            return None;
        }
        let wakeup = self.pending_wakeups[0];
        for index in 1..self.pending_len {
            self.pending_wakeups[index - 1] = self.pending_wakeups[index];
        }
        self.pending_len -= 1;
        self.pending_wakeups[self.pending_len] = PendingWakeup::EMPTY;
        Some(wakeup)
    }
}

static ENDPOINTS: IrqSpinLock<EndpointTable> =
    IrqSpinLock::new(EndpointTable::new(), ENDPOINT_LOCK_RANK);

// D37-B2: each input subscriber receives an independent bounded endpoint.
pub const MAX_INPUT_SUBSCRIBERS: usize = 4;
const INPUT_SUBSCRIBER_LOCK_RANK: u16 = 17;
#[derive(Clone, Copy)]
struct InputSubscriber {
    broker_pid: u64,
    master_object_id: u64,
    client_pid: u64,
    endpoint_write: u64,
    generation: u64,
    delivered: u64,
    dropped: u64,
    active: bool,
}
impl InputSubscriber {
    const EMPTY: Self = Self {
        broker_pid: 0,
        master_object_id: 0,
        client_pid: 0,
        endpoint_write: 0,
        generation: 0,
        delivered: 0,
        dropped: 0,
        active: false,
    };
}
struct InputSubscriberTable {
    entries: [InputSubscriber; MAX_INPUT_SUBSCRIBERS],
}
impl InputSubscriberTable {
    const fn new() -> Self {
        Self {
            entries: [InputSubscriber::EMPTY; MAX_INPUT_SUBSCRIBERS],
        }
    }
}
static INPUT_SUBSCRIBERS: IrqSpinLock<InputSubscriberTable> =
    IrqSpinLock::new(InputSubscriberTable::new(), INPUT_SUBSCRIBER_LOCK_RANK);

fn next_object_id() -> Result<u64, IpcError> {
    let value = NEXT_OBJECT_ID
        .try_update(Ordering::AcqRel, Ordering::Acquire, |current| {
            current.checked_add(1).filter(|next| *next < (1u64 << 32))
        })
        .map_err(|_| IpcError::TableFull)?;
    Ok(OBJECT_ID_PREFIX | value)
}

fn map_validation_error(error: capability::ValidationError) -> IpcError {
    match error {
        capability::ValidationError::InvalidHandle => IpcError::InvalidHandle,
        capability::ValidationError::PermissionDenied => IpcError::PermissionDenied,
        capability::ValidationError::LockFailure => IpcError::LockFailure,
    }
}

fn decode_type(raw: u64) -> Result<IpcType, IpcError> {
    match raw {
        1 => Ok(IpcType::Notify),
        2 => Ok(IpcType::Request),
        3 => Ok(IpcType::Response),
        4 => Ok(IpcType::DeviceIo),
        _ => Err(IpcError::InvalidMessageType),
    }
}

/// Create a bidirectional endpoint and return its opaque owner capability.
/// The owner receives READ|WRITE|GRANT; delegated handles may only attenuate.
pub fn create(owner_pid: u64) -> Result<u64, IpcError> {
    if owner_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let object_id = next_object_id()?;
    let handle = capability::grant_object(
        owner_pid,
        ObjectType::IpcEndpoint,
        object_id,
        CapRights::READ | CapRights::WRITE | CapRights::GRANT,
    )
    .map_err(|_| IpcError::TableFull)?;

    let mut table = match ENDPOINTS.lock_irqsave() {
        Ok(guard) => guard,
        Err(_) => {
            let _ = capability::revoke(owner_pid, handle);
            return Err(IpcError::LockFailure);
        }
    };
    let Some(slot) = table.entries.iter_mut().find(|entry| !entry.active) else {
        drop(table);
        let _ = capability::revoke(owner_pid, handle);
        return Err(IpcError::TableFull);
    };
    *slot = Endpoint {
        object_id,
        owner_pid,
        active: true,
        ..Endpoint::EMPTY
    };
    Ok(handle)
}

/// Delegate a subset of endpoint rights. The source must carry GRANT.
pub fn delegate(
    owner_pid: u64,
    endpoint_handle: u64,
    recipient_pid: u64,
    rights: CapRights,
) -> Result<u64, IpcError> {
    let object_id =
        capability::object_identity(owner_pid, endpoint_handle, ObjectType::IpcEndpoint)
            .ok_or(IpcError::InvalidHandle)?;
    let table = ENDPOINTS
        .lock_irqsave()
        .map_err(|_| IpcError::LockFailure)?;
    if !table
        .entries
        .iter()
        .any(|entry| entry.active && entry.object_id == object_id)
    {
        return Err(IpcError::EndpointClosed);
    }
    drop(table);
    capability::delegate(owner_pid, endpoint_handle, recipient_pid, rights)
        .map_err(|_| IpcError::PermissionDenied)
}

/// Register a client with a private bounded queue. The broker master
/// capability must include WRITE|GRANT; the client receives READ only.
pub fn register_input_subscriber(
    broker_pid: u64,
    master_handle: u64,
    client_pid: u64,
) -> Result<u64, IpcError> {
    if broker_pid == 0 || client_pid == 0 || broker_pid == client_pid {
        return Err(IpcError::InvalidProcess);
    }
    let master_object_id = capability::with_validated(
        broker_pid,
        master_handle,
        ObjectType::IpcEndpoint,
        CapRights::WRITE | CapRights::GRANT,
        |object_id| object_id,
    )
    .map_err(map_validation_error)?;
    {
        let table = INPUT_SUBSCRIBERS
            .lock_irqsave()
            .map_err(|_| IpcError::LockFailure)?;
        if table.entries.iter().any(|entry| {
            entry.active
                && entry.master_object_id == master_object_id
                && entry.client_pid == client_pid
        }) {
            return Err(IpcError::PermissionDenied);
        }
        if !table.entries.iter().any(|entry| !entry.active) {
            return Err(IpcError::TableFull);
        }
    }
    let endpoint_write = create(broker_pid)?;
    let client_read = match delegate(broker_pid, endpoint_write, client_pid, CapRights::READ) {
        Ok(handle) => handle,
        Err(error) => {
            let _ = close(broker_pid, endpoint_write);
            return Err(error);
        }
    };
    let mut table = match INPUT_SUBSCRIBERS.lock_irqsave() {
        Ok(table) => table,
        Err(_) => {
            let _ = close(broker_pid, endpoint_write);
            return Err(IpcError::LockFailure);
        }
    };
    let Some(slot) = table.entries.iter_mut().find(|entry| !entry.active) else {
        drop(table);
        let _ = close(broker_pid, endpoint_write);
        return Err(IpcError::TableFull);
    };
    let generation =
        match NEXT_INPUT_SUBSCRIPTION.try_update(Ordering::AcqRel, Ordering::Acquire, |current| {
            current.checked_add(1).filter(|next| *next != 0)
        }) {
            Ok(value) => value,
            Err(_) => {
                drop(table);
                let _ = close(broker_pid, endpoint_write);
                return Err(IpcError::TableFull);
            }
        };
    *slot = InputSubscriber {
        broker_pid,
        master_object_id,
        client_pid,
        endpoint_write,
        generation,
        delivered: 0,
        dropped: 0,
        active: true,
    };
    Ok(client_read)
}

/// Fan out one complete event into each subscriber's independent queue.
pub fn publish_input_event(
    broker_pid: u64,
    master_handle: u64,
    sequence: u64,
    arg1: u64,
    arg2: u64,
) -> Result<(usize, usize), IpcError> {
    let master_object_id = capability::with_validated(
        broker_pid,
        master_handle,
        ObjectType::IpcEndpoint,
        CapRights::WRITE,
        |object_id| object_id,
    )
    .map_err(map_validation_error)?;
    let (copy, count) = {
        let table = INPUT_SUBSCRIBERS
            .lock_irqsave()
            .map_err(|_| IpcError::LockFailure)?;
        let mut copy = [InputSubscriber::EMPTY; MAX_INPUT_SUBSCRIBERS];
        let mut count = 0;
        for entry in table.entries.iter().copied() {
            if entry.active
                && entry.broker_pid == broker_pid
                && entry.master_object_id == master_object_id
            {
                copy[count] = entry;
                count += 1;
            }
        }
        (copy, count)
    };
    let mut delivered = 0usize;
    let mut dropped = 0usize;
    for subscriber in copy[..count].iter().copied() {
        match send_full(
            broker_pid,
            subscriber.endpoint_write,
            IpcType::Notify as u64,
            sequence,
            arg1,
            arg2,
        ) {
            Ok(()) => {
                delivered += 1;
                if let Ok(mut table) = INPUT_SUBSCRIBERS.lock_irqsave() {
                    if let Some(entry) = table.entries.iter_mut().find(|entry| {
                        entry.active
                            && entry.client_pid == subscriber.client_pid
                            && entry.master_object_id == master_object_id
                            && entry.generation == subscriber.generation
                    }) {
                        entry.delivered = entry.delivered.saturating_add(1);
                    }
                }
            }
            Err(IpcError::QueueFull) => {
                dropped += 1;
                if let Ok(mut table) = INPUT_SUBSCRIBERS.lock_irqsave() {
                    if let Some(entry) = table.entries.iter_mut().find(|entry| {
                        entry.active
                            && entry.client_pid == subscriber.client_pid
                            && entry.master_object_id == master_object_id
                            && entry.generation == subscriber.generation
                    }) {
                        entry.dropped = entry.dropped.saturating_add(1);
                    }
                }
            }
            Err(IpcError::EndpointClosed | IpcError::InvalidHandle) => {
                let _ = remove_input_subscription(subscriber.client_pid, subscriber.generation);
            }
            Err(error) => return Err(error),
        }
    }
    Ok((delivered, dropped))
}

/// Remove exactly one generation of a subscription. This is used by fan-out
/// error recovery so an old snapshot cannot remove a freshly re-registered PID.
fn remove_input_subscription(client_pid: u64, generation: u64) -> Result<bool, IpcError> {
    let removed = {
        let mut table = INPUT_SUBSCRIBERS
            .lock_irqsave()
            .map_err(|_| IpcError::LockFailure)?;
        let mut found = InputSubscriber::EMPTY;
        for entry in table.entries.iter_mut() {
            if entry.active && entry.client_pid == client_pid && entry.generation == generation {
                found = *entry;
                *entry = InputSubscriber::EMPTY;
                break;
            }
        }
        found
    };
    if !removed.active {
        return Ok(false);
    }
    let _ = close(removed.broker_pid, removed.endpoint_write);
    Ok(true)
}

/// Process-exit cleanup removes every subscription held by the PID, including
/// subscriptions to more than one broker, before endpoint/capability teardown.
pub fn remove_input_subscriber(client_pid: u64) -> Result<usize, IpcError> {
    if client_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let mut removed = [InputSubscriber::EMPTY; MAX_INPUT_SUBSCRIBERS];
    let count = {
        let mut table = INPUT_SUBSCRIBERS
            .lock_irqsave()
            .map_err(|_| IpcError::LockFailure)?;
        let mut count = 0;
        for entry in table.entries.iter_mut() {
            if entry.active && entry.client_pid == client_pid {
                removed[count] = *entry;
                count += 1;
                *entry = InputSubscriber::EMPTY;
            }
        }
        count
    };
    for entry in removed[..count].iter().copied() {
        let _ = close(entry.broker_pid, entry.endpoint_write);
    }
    Ok(count)
}

/// Broker-exit cleanup invalidates every endpoint and delegated READ handle.
pub fn remove_input_broker(broker_pid: u64) -> Result<usize, IpcError> {
    if broker_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let mut removed = [InputSubscriber::EMPTY; MAX_INPUT_SUBSCRIBERS];
    let count = {
        let mut table = INPUT_SUBSCRIBERS
            .lock_irqsave()
            .map_err(|_| IpcError::LockFailure)?;
        let mut count = 0;
        for entry in table.entries.iter_mut() {
            if entry.active && entry.broker_pid == broker_pid {
                removed[count] = *entry;
                count += 1;
                *entry = InputSubscriber::EMPTY;
            }
        }
        count
    };
    for entry in removed[..count].iter().copied() {
        let _ = close(broker_pid, entry.endpoint_write);
    }
    Ok(count)
}

pub fn input_subscriber_stats(client_pid: u64) -> Option<(u64, u64)> {
    let table = INPUT_SUBSCRIBERS.lock_irqsave().ok()?;
    table
        .entries
        .iter()
        .find(|entry| entry.active && entry.client_pid == client_pid)
        .map(|entry| (entry.delivered, entry.dropped))
}

/// Arm the deterministic in-kernel regression sender for a process-owned
/// endpoint. The timer hook will publish only after this PID is actually on
/// the endpoint wait list, guaranteeing that the QEMU probe exercises park
/// followed by wake rather than merely receiving an already queued message.
pub fn arm_test_wakeup(receiver_pid: u64, endpoint_handle: u64) -> Result<(), IpcError> {
    if receiver_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let object_id =
        capability::object_identity(receiver_pid, endpoint_handle, ObjectType::IpcEndpoint)
            .ok_or(IpcError::InvalidHandle)?;
    let table = ENDPOINTS
        .lock_irqsave()
        .map_err(|_| IpcError::LockFailure)?;
    let endpoint = table
        .entries
        .iter()
        .find(|entry| entry.active && entry.object_id == object_id)
        .ok_or(IpcError::EndpointClosed)?;
    if endpoint.owner_pid != receiver_pid || endpoint.len != 0 || endpoint.waiter_len != 0 {
        return Err(IpcError::PermissionDenied);
    }
    drop(table);
    TEST_WAKE_PID.store(receiver_pid, Ordering::Release);
    TEST_WAKE_HANDLE.store(endpoint_handle, Ordering::Release);
    TEST_WAKE_ARMED.store(true, Ordering::Release);
    Ok(())
}

/// IRQ0-only test hook. It does nothing in normal operation unless the
/// regression harness armed it, and it sends only after waiter publication.
pub(crate) fn timer_test_hook() -> Result<bool, IpcError> {
    if !TEST_WAKE_ARMED.load(Ordering::Acquire) {
        return Ok(false);
    }
    let receiver_pid = TEST_WAKE_PID.load(Ordering::Acquire);
    let endpoint_handle = TEST_WAKE_HANDLE.load(Ordering::Acquire);
    let object_id =
        capability::object_identity(receiver_pid, endpoint_handle, ObjectType::IpcEndpoint)
            .ok_or(IpcError::InvalidHandle)?;
    let waiting = {
        let table = ENDPOINTS
            .lock_irqsave()
            .map_err(|_| IpcError::LockFailure)?;
        table.entries.iter().any(|entry| {
            entry.active
                && entry.object_id == object_id
                && entry.waiters[..entry.waiter_len].contains(&receiver_pid)
        })
    };
    if !waiting {
        return Ok(false);
    }
    if TEST_WAKE_ARMED
        .compare_exchange(true, false, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return Ok(false);
    }
    send(
        receiver_pid,
        endpoint_handle,
        1,
        TEST_WAKE_ARG0,
        TEST_WAKE_ARG1,
    )?;
    Ok(true)
}

/// Enqueue one fixed-size message. Sender PID is always supplied by the kernel.
pub fn send(
    sender_pid: u64,
    endpoint_handle: u64,
    message_type: u64,
    arg0: u64,
    arg1: u64,
) -> Result<(), IpcError> {
    send_full(sender_pid, endpoint_handle, message_type, arg0, arg1, 0)
}

/// Enqueue a message with three payload words (24 bytes), preserving complete
/// fixed-width InputEvent records without user pointers or truncation.
pub fn send_full(
    sender_pid: u64,
    endpoint_handle: u64,
    message_type: u64,
    arg0: u64,
    arg1: u64,
    arg2: u64,
) -> Result<(), IpcError> {
    if sender_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let message_type = decode_type(message_type)?;
    let (object_id, waiter) = capability::with_validated(
        sender_pid,
        endpoint_handle,
        ObjectType::IpcEndpoint,
        CapRights::WRITE,
        |object_id| {
            let mut table = ENDPOINTS
                .lock_irqsave()
                .map_err(|_| IpcError::LockFailure)?;
            let endpoint = table
                .entries
                .iter_mut()
                .find(|entry| entry.active && entry.object_id == object_id)
                .ok_or(IpcError::EndpointClosed)?;
            endpoint.push(ReceivedMessage {
                sender_pid,
                message_type,
                arg0,
                arg1,
                arg2,
            })?;
            Ok((object_id, endpoint.pop_waiter()))
        },
    )
    .map_err(map_validation_error)??;

    // The endpoint lock is released before entering the process manager. The
    // current Ring-3 scheduler is BSP-only; the syscall gate keeps local IRQs
    // disabled across enqueue, waiter publication and scheduler transition.
    let mut next_waiter = waiter;
    while let Some(pid) = next_waiter {
        match crate::process::wake_ipc_waiter(pid, object_id) {
            Ok(true) => break,
            Ok(false) => next_waiter = pop_waiter_for_object(object_id)?,
            Err(_) => {
                queue_pending_wakeup(pid, object_id)?;
                break;
            }
        }
    }
    Ok(())
}

/// Dequeue the oldest message from an endpoint, or return None when empty.
pub fn receive(
    receiver_pid: u64,
    endpoint_handle: u64,
) -> Result<Option<ReceivedMessage>, IpcError> {
    if receiver_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    capability::with_validated(
        receiver_pid,
        endpoint_handle,
        ObjectType::IpcEndpoint,
        CapRights::READ,
        |object_id| {
            let mut table = ENDPOINTS
                .lock_irqsave()
                .map_err(|_| IpcError::LockFailure)?;
            let endpoint = table
                .entries
                .iter_mut()
                .find(|entry| entry.active && entry.object_id == object_id)
                .ok_or(IpcError::EndpointClosed)?;
            Ok(endpoint.pop())
        },
    )
    .map_err(map_validation_error)?
}

/// Register the current receiver after an empty nonblocking receive. `Some`
/// returns the endpoint object identity to bind into the PCB wait state;
/// `None` means a message arrived before registration and the caller must retry
/// the dequeue without parking. The syscall gate keeps this transition atomic
/// against the BSP-only Ring-3 sender path.
pub fn register_waiter(receiver_pid: u64, endpoint_handle: u64) -> Result<Option<u64>, IpcError> {
    if receiver_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    capability::with_validated(
        receiver_pid,
        endpoint_handle,
        ObjectType::IpcEndpoint,
        CapRights::READ,
        |object_id| {
            let mut table = ENDPOINTS
                .lock_irqsave()
                .map_err(|_| IpcError::LockFailure)?;
            let endpoint = table
                .entries
                .iter_mut()
                .find(|entry| entry.active && entry.object_id == object_id)
                .ok_or(IpcError::EndpointClosed)?;
            if endpoint.len != 0 {
                return Ok(None);
            }
            endpoint.add_waiter(receiver_pid)?;
            Ok(Some(object_id))
        },
    )
    .map_err(map_validation_error)?
}

/// Remove a waiter if scheduler preparation fails before the process is parked.
pub fn unregister_waiter(receiver_pid: u64, endpoint_handle: u64) -> Result<(), IpcError> {
    if receiver_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    capability::with_validated(
        receiver_pid,
        endpoint_handle,
        ObjectType::IpcEndpoint,
        CapRights::READ,
        |object_id| {
            let mut table = ENDPOINTS
                .lock_irqsave()
                .map_err(|_| IpcError::LockFailure)?;
            if let Some(endpoint) = table
                .entries
                .iter_mut()
                .find(|entry| entry.active && entry.object_id == object_id)
            {
                endpoint.remove_waiter(receiver_pid);
            }
            Ok(())
        },
    )
    .map_err(map_validation_error)?
}

fn pop_waiter_for_object(object_id: u64) -> Result<Option<u64>, IpcError> {
    let mut table = ENDPOINTS
        .lock_irqsave()
        .map_err(|_| IpcError::LockFailure)?;
    let Some(endpoint) = table
        .entries
        .iter_mut()
        .find(|entry| entry.active && entry.object_id == object_id)
    else {
        return Ok(None);
    };
    Ok(endpoint.pop_waiter())
}

fn queue_pending_wakeup(pid: u64, object_id: u64) -> Result<(), IpcError> {
    let mut table = ENDPOINTS
        .lock_irqsave()
        .map_err(|_| IpcError::LockFailure)?;
    table.queue_wakeup(pid, object_id)
}

/// Drain endpoint-close wakeups after the process-manager critical section has
/// ended. This is called from the timer path and never nests the endpoint lock
/// with the process-manager borrow.
pub(crate) fn drain_pending_wakeups() -> Result<usize, IpcError> {
    let mut awakened = 0usize;
    loop {
        let pending = {
            let mut table = ENDPOINTS
                .lock_irqsave()
                .map_err(|_| IpcError::LockFailure)?;
            table.take_wakeup()
        };
        let Some(pending) = pending else {
            break;
        };
        if crate::process::wake_ipc_waiter(pending.pid, pending.object_id)
            .map_err(|_| IpcError::LockFailure)?
        {
            awakened += 1;
        }
    }
    Ok(awakened)
}

/// Close an endpoint. Only its creator can close it; all delegated handles
/// become stale through capability-tree revocation.
pub fn close(owner_pid: u64, endpoint_handle: u64) -> Result<usize, IpcError> {
    if owner_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let mut wakeups = [PendingWakeup::EMPTY; MAX_ENDPOINT_WAITERS];
    let mut wake_count = 0usize;
    let result = capability::revoke_with(
        owner_pid,
        endpoint_handle,
        ObjectType::IpcEndpoint,
        |object_id| {
            let mut table = ENDPOINTS
                .lock_irqsave()
                .map_err(|_| IpcError::LockFailure)?;
            let endpoint = table
                .entries
                .iter_mut()
                .find(|entry| entry.active && entry.object_id == object_id)
                .ok_or(IpcError::EndpointClosed)?;
            if endpoint.owner_pid != owner_pid {
                return Err(IpcError::PermissionDenied);
            }
            while let Some(pid) = endpoint.pop_waiter() {
                if wake_count < wakeups.len() {
                    wakeups[wake_count] = PendingWakeup { pid, object_id };
                    wake_count += 1;
                }
            }
            endpoint.clear();
            endpoint.active = false;
            endpoint.object_id = 0;
            endpoint.owner_pid = 0;
            Ok(())
        },
    )
    .map_err(map_validation_error)?;
    let (revoked, ()) = result?;
    for wakeup in wakeups[..wake_count].iter().copied() {
        queue_pending_wakeup(wakeup.pid, wakeup.object_id)?;
    }
    Ok(revoked)
}

/// Remove a terminating process from every endpoint receiver wait list. This
/// prevents dead PIDs from consuming bounded waiter slots indefinitely.
pub fn remove_waiter_pid(pid: u64) -> Result<usize, IpcError> {
    if pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let mut table = ENDPOINTS
        .lock_irqsave()
        .map_err(|_| IpcError::LockFailure)?;
    let mut removed = 0usize;
    for endpoint in table.entries.iter_mut() {
        if endpoint.active && endpoint.waiters[..endpoint.waiter_len].contains(&pid) {
            endpoint.remove_waiter(pid);
            removed += 1;
        }
    }
    Ok(removed)
}

/// Process-exit cleanup for endpoints owned by this PID. Capability descendants
/// are invalidated by the process teardown's subsequent revoke_owner call.
pub fn close_owner(owner_pid: u64) -> Result<usize, IpcError> {
    if owner_pid == 0 {
        return Err(IpcError::InvalidProcess);
    }
    let mut table = ENDPOINTS
        .lock_irqsave()
        .map_err(|_| IpcError::LockFailure)?;
    let mut closed = 0;
    let mut wakeups = [PendingWakeup::EMPTY; MAX_ENDPOINTS * MAX_ENDPOINT_WAITERS];
    let mut wake_count = 0usize;
    for endpoint in table.entries.iter_mut() {
        if endpoint.active && endpoint.owner_pid == owner_pid {
            let object_id = endpoint.object_id;
            while let Some(pid) = endpoint.pop_waiter() {
                if wake_count < wakeups.len() {
                    wakeups[wake_count] = PendingWakeup { pid, object_id };
                    wake_count += 1;
                }
            }
            endpoint.clear();
            endpoint.active = false;
            endpoint.object_id = 0;
            endpoint.owner_pid = 0;
            closed += 1;
        }
    }
    for wakeup in wakeups[..wake_count].iter().copied() {
        table.queue_wakeup(wakeup.pid, wakeup.object_id)?;
    }
    Ok(closed)
}

fn input_fanout_self_test() -> Result<(), &'static str> {
    const BROKER: u64 = u64::MAX - 0xB201;
    const CLIENT_A: u64 = u64::MAX - 0xB202;
    const CLIENT_B: u64 = u64::MAX - 0xB203;
    let master = create(BROKER).map_err(|_| "D37-B2 master endpoint creation failed")?;
    let read_a = register_input_subscriber(BROKER, master, CLIENT_A)
        .map_err(|_| "D37-B2 client A registration failed")?;
    let read_b = register_input_subscriber(BROKER, master, CLIENT_B)
        .map_err(|_| "D37-B2 client B registration failed")?;
    if register_input_subscriber(BROKER, master, CLIENT_A).is_ok() {
        return Err("D37-B2 duplicate client registration was accepted");
    }
    if publish_input_event(CLIENT_A, read_a, 1, 2, 3) != Err(IpcError::PermissionDenied) {
        return Err("D37-B2 client without broker WRITE authority published input");
    }
    for sequence in 1..=ENDPOINT_CAPACITY as u64 {
        let (sent, dropped) = publish_input_event(BROKER, master, sequence, 0xAA, 0xBB)
            .map_err(|_| "D37-B2 fan-out publish failed")?;
        if sent != 2 || dropped != 0 {
            return Err("D37-B2 independent queue delivery failed");
        }
    }
    for sequence in 1..=ENDPOINT_CAPACITY as u64 {
        let message = receive(CLIENT_B, read_b)
            .map_err(|_| "D37-B2 client B receive failed")?
            .ok_or("D37-B2 client B queue unexpectedly empty")?;
        if message.arg0 != sequence {
            return Err("D37-B2 client B FIFO order failed");
        }
    }
    let (sent, dropped) = publish_input_event(BROKER, master, 99, 0xCC, 0xDD)
        .map_err(|_| "D37-B2 post-drain fan-out failed")?;
    if sent != 1 || dropped != 1 {
        return Err("D37-B2 per-client saturation isolation failed");
    }
    if input_subscriber_stats(CLIENT_A) != Some((ENDPOINT_CAPACITY as u64, 1))
        || input_subscriber_stats(CLIENT_B) != Some((ENDPOINT_CAPACITY as u64 + 1, 0))
    {
        return Err("D37-B2 per-client delivery/drop accounting failed");
    }
    if remove_input_subscriber(CLIENT_A).map_err(|_| "D37-B2 client A removal failed")? != 1 {
        return Err("D37-B2 client A removal count failed");
    }
    if remove_input_subscriber(CLIENT_A).map_err(|_| "D37-C repeated client cleanup failed")? != 0 {
        return Err("D37-C client cleanup was not idempotent");
    }
    if receive(CLIENT_A, read_a) != Err(IpcError::InvalidHandle) {
        return Err("D37-B2 removed client retained its READ capability");
    }
    let (sent, dropped) = publish_input_event(BROKER, master, 100, 0, 0)
        .map_err(|_| "D37-B2 post-unsubscribe publish failed")?;
    if sent != 1 || dropped != 0 {
        return Err("D37-B2 remaining subscriber was disrupted");
    }
    if receive(CLIENT_B, read_b)
        .map_err(|_| "D37-B2 remaining client receive failed")?
        .is_none()
    {
        return Err("D37-B2 remaining subscriber missed post-unsubscribe event");
    }
    if remove_input_subscriber(CLIENT_B).map_err(|_| "D37-B2 client B removal failed")? != 1 {
        return Err("D37-B2 client B removal count failed");
    }

    // D37-C churn: repeatedly reuse the same client PID while proving every
    // prior delegated handle remains stale and cannot alias the new endpoint.
    let churn_client = u64::MAX - 0xB204;
    let mut stale_handles = [0u64; 8];
    for cycle in 0..stale_handles.len() {
        let handle = register_input_subscriber(BROKER, master, churn_client)
            .map_err(|_| "D37-C churn registration failed")?;
        if publish_input_event(BROKER, master, 200 + cycle as u64, cycle as u64, 0)
            .map_err(|_| "D37-C churn publish failed")?
            != (1, 0)
        {
            return Err("D37-C churn delivery accounting failed");
        }
        let received = receive(churn_client, handle)
            .map_err(|_| "D37-C churn receive failed")?
            .ok_or("D37-C churn event missing")?;
        if received.arg0 != 200 + cycle as u64 {
            return Err("D37-C churn FIFO sequence mismatch");
        }
        stale_handles[cycle] = handle;
        if remove_input_subscriber(churn_client).map_err(|_| "D37-C churn unsubscribe failed")? != 1
        {
            return Err("D37-C churn unsubscribe count mismatch");
        }
        if receive(churn_client, handle) != Err(IpcError::InvalidHandle) {
            return Err("D37-C stale delegated handle survived churn");
        }
    }
    let fresh_handle = register_input_subscriber(BROKER, master, churn_client)
        .map_err(|_| "D37-C fresh generation registration failed")?;
    for stale in stale_handles {
        if receive(churn_client, stale) != Err(IpcError::InvalidHandle) {
            return Err("D37-C stale generation aliased fresh registration");
        }
    }
    if receive(churn_client, fresh_handle)
        .map_err(|_| "D37-C fresh handle validation failed")?
        .is_some()
    {
        return Err("D37-C fresh queue was not empty");
    }
    if remove_input_subscriber(churn_client).map_err(|_| "D37-C final churn cleanup failed")? != 1 {
        return Err("D37-C final churn cleanup count mismatch");
    }
    if publish_input_event(BROKER, master, 300, 0, 0)
        .map_err(|_| "D37-C zero-subscriber publish failed")?
        != (0, 0)
    {
        return Err("D37-C zero-subscriber broker idle count was not zero");
    }

    // Broker termination closes all subscriber endpoints. A replacement
    // broker can register the same client PID with a fresh, non-aliasing cap.
    let broker_exit_read = register_input_subscriber(BROKER, master, CLIENT_B)
        .map_err(|_| "D37-C broker-exit subscription setup failed")?;
    if remove_input_broker(BROKER).map_err(|_| "D37-C broker teardown failed")? != 1 {
        return Err("D37-C broker teardown did not remove its active subscriber");
    }
    if remove_input_broker(BROKER).map_err(|_| "D37-C repeated broker cleanup failed")? != 0 {
        return Err("D37-C broker cleanup was not idempotent");
    }
    if receive(CLIENT_B, broker_exit_read) != Err(IpcError::InvalidHandle) {
        return Err("D37-C broker exit left delegated client handle usable");
    }
    close(BROKER, master).map_err(|_| "D37-C old master close failed")?;
    let replacement_broker = BROKER - 0x10;
    let replacement_master = create(replacement_broker)
        .map_err(|_| "D37-C replacement broker endpoint creation failed")?;
    let replacement_read =
        register_input_subscriber(replacement_broker, replacement_master, CLIENT_A)
            .map_err(|_| "D37-C replacement broker registration failed")?;
    if receive(CLIENT_A, read_a) != Err(IpcError::InvalidHandle) {
        return Err("D37-C old broker capability remained usable");
    }
    if publish_input_event(replacement_broker, replacement_master, 301, 0xCAFE, 0xBEEF)
        .map_err(|_| "D37-C replacement broker publish failed")?
        != (1, 0)
    {
        return Err("D37-C replacement broker fan-out failed");
    }
    let replacement_event = receive(CLIENT_A, replacement_read)
        .map_err(|_| "D37-C replacement broker receive failed")?
        .ok_or("D37-C replacement broker event missing")?;
    if replacement_event.arg0 != 301 {
        return Err("D37-C replacement broker event corrupted");
    }
    if remove_input_subscriber(CLIENT_A).map_err(|_| "D37-C replacement client cleanup failed")?
        != 1
    {
        return Err("D37-C replacement client cleanup count mismatch");
    }
    close(replacement_broker, replacement_master)
        .map_err(|_| "D37-C replacement master close failed")?;
    let _ = capability::revoke_owner(BROKER);
    let _ = capability::revoke_owner(replacement_broker);
    let _ = capability::revoke_owner(CLIENT_A);
    let _ = capability::revoke_owner(CLIENT_B);
    let _ = capability::revoke_owner(churn_client);
    Ok(())
}

/// Deterministic allocation-free endpoint contract test, including queue wrap,
/// FIFO, forged sender isolation, rights checks, saturation and close cleanup.
fn waiter_queue_self_test() -> Result<(), &'static str> {
    let mut endpoint = Endpoint::EMPTY;
    for pid in 1..=MAX_ENDPOINT_WAITERS as u64 {
        endpoint
            .add_waiter(pid)
            .map_err(|_| "waiter queue rejected a valid PID")?;
    }
    // Duplicate registration must be idempotent, not consume another slot.
    endpoint
        .add_waiter(3)
        .map_err(|_| "duplicate waiter registration failed")?;
    if endpoint.waiter_len != MAX_ENDPOINT_WAITERS
        || endpoint.add_waiter(MAX_ENDPOINT_WAITERS as u64 + 1) != Err(IpcError::WaitQueueFull)
    {
        return Err("waiter queue capacity boundary failed");
    }
    endpoint.remove_waiter(4);
    endpoint
        .add_waiter(MAX_ENDPOINT_WAITERS as u64 + 1)
        .map_err(|_| "waiter queue did not recover a released slot")?;
    let expected = [1u64, 2, 3, 5, 6, 7, 8, 9];
    for pid in expected {
        if endpoint.pop_waiter() != Some(pid) {
            return Err("waiter queue FIFO order or removal failed");
        }
    }
    if endpoint.pop_waiter().is_some() || endpoint.waiter_len != 0 {
        return Err("waiter queue did not drain completely");
    }
    endpoint
        .add_waiter(10)
        .map_err(|_| "waiter queue failed after drain")?;
    endpoint.clear();
    if endpoint.waiter_len != 0 || endpoint.pop_waiter().is_some() {
        return Err("endpoint clear retained stale waiters");
    }
    Ok(())
}

fn multi_waiter_close_self_test() -> Result<(), &'static str> {
    const OWNER: u64 = u64::MAX - 0xD310;
    const WAITERS: [u64; 3] = [u64::MAX - 0xD311, u64::MAX - 0xD312, u64::MAX - 0xD313];
    let root = create(OWNER).map_err(|_| "multi-waiter endpoint creation failed")?;
    let mut handles = [0u64; WAITERS.len()];
    for (index, pid) in WAITERS.iter().copied().enumerate() {
        handles[index] = delegate(OWNER, root, pid, CapRights::READ)
            .map_err(|_| "multi-waiter READ delegation failed")?;
        if register_waiter(pid, handles[index])
            .map_err(|_| "multi-waiter registration failed")?
            .is_none()
        {
            return Err("empty endpoint refused a valid waiter");
        }
    }
    if remove_waiter_pid(WAITERS[1]).map_err(|_| "waiter process-exit removal failed")? != 1 {
        return Err("process exit did not remove exactly its endpoint waiter");
    }
    if close(OWNER, root).map_err(|_| "multi-waiter endpoint close failed")? != 4 {
        return Err("multi-waiter close did not revoke all endpoint capabilities");
    }
    {
        let table = ENDPOINTS
            .lock_irqsave()
            .map_err(|_| "multi-waiter table lock failed")?;
        if table.pending_len != 2 {
            return Err("endpoint close did not queue wakeups for every remaining waiter");
        }
    }
    if drain_pending_wakeups().map_err(|_| "multi-waiter pending wakeup drain failed")? != 0 {
        return Err("synthetic waiter unexpectedly matched a live scheduler process");
    }
    {
        let table = ENDPOINTS
            .lock_irqsave()
            .map_err(|_| "multi-waiter table lock failed")?;
        if table.pending_len != 0 {
            return Err("pending close wakeups were not fully drained");
        }
    }
    for (index, pid) in WAITERS.iter().copied().enumerate() {
        if receive(pid, handles[index]) != Err(IpcError::InvalidHandle) {
            return Err("closed endpoint capability remained usable");
        }
    }
    Ok(())
}

pub fn self_test() -> Result<(), &'static str> {
    waiter_queue_self_test()?;
    multi_waiter_close_self_test()?;

    const OWNER: u64 = u64::MAX - 0xD300;
    const SENDER: u64 = u64::MAX - 0xD301;
    const RECEIVER: u64 = u64::MAX - 0xD302;
    let root = create(OWNER).map_err(|_| "IPC endpoint creation failed")?;
    let write_cap = delegate(OWNER, root, SENDER, CapRights::WRITE)
        .map_err(|_| "IPC WRITE delegation failed")?;
    let read_cap = delegate(OWNER, root, RECEIVER, CapRights::READ)
        .map_err(|_| "IPC READ delegation failed")?;

    if send(RECEIVER, read_cap, 1, 0, 0) != Err(IpcError::PermissionDenied) {
        return Err("IPC accepted send without WRITE authority");
    }
    if receive(SENDER, write_cap).is_ok() {
        return Err("IPC accepted receive without READ authority");
    }
    if send(SENDER, write_cap, 99, 0, 0) != Err(IpcError::InvalidMessageType) {
        return Err("IPC accepted an invalid message type");
    }
    if send(SENDER, root, 1, 0, 0) != Err(IpcError::InvalidHandle) {
        return Err("IPC capability holder isolation failed");
    }

    for value in 0..ENDPOINT_CAPACITY as u64 {
        send(SENDER, write_cap, 2, value, value ^ 0x55AA)
            .map_err(|_| "IPC FIFO enqueue failed before capacity")?;
    }
    if send(SENDER, write_cap, 2, 99, 99) != Err(IpcError::QueueFull) {
        return Err("IPC queue saturation did not reject the extra message");
    }
    for value in 0..ENDPOINT_CAPACITY as u64 {
        let message = receive(RECEIVER, read_cap)
            .map_err(|_| "IPC dequeue failed")?
            .ok_or("IPC queue returned empty before draining")?;
        if message.sender_pid != SENDER
            || message.message_type != IpcType::Request
            || message.arg0 != value
            || message.arg1 != (value ^ 0x55AA)
        {
            return Err("IPC FIFO order or kernel-stamped sender identity failed");
        }
    }
    if receive(RECEIVER, read_cap)
        .map_err(|_| "IPC empty read failed")?
        .is_some()
    {
        return Err("IPC empty queue returned a message");
    }

    // D37-B: verify the third payload word survives the complete IPC path.
    send_full(
        SENDER,
        write_cap,
        1,
        0x1122_3344_5566_7788,
        0x99AA_BBCC_DDEE_FF00,
        0x0123_4567_89AB_CDEF,
    )
    .map_err(|_| "IPC 24-byte event payload enqueue failed")?;
    let event_message = receive(RECEIVER, read_cap)
        .map_err(|_| "IPC 24-byte event payload receive failed")?
        .ok_or("IPC 24-byte event payload missing")?;
    if event_message.sender_pid != SENDER
        || event_message.arg0 != 0x1122_3344_5566_7788
        || event_message.arg1 != 0x99AA_BBCC_DDEE_FF00
        || event_message.arg2 != 0x0123_4567_89AB_CDEF
    {
        return Err("IPC three-word event payload or sender identity was corrupted");
    }

    // Exercise circular queue wrap after a full drain.
    for value in 100..104 {
        send(SENDER, write_cap, 1, value, 0)
            .map_err(|_| "IPC queue failed after dequeue freed capacity")?;
    }
    for value in 100..104 {
        let message = receive(RECEIVER, read_cap)
            .map_err(|_| "IPC wrapped dequeue failed")?
            .ok_or("IPC wrapped queue unexpectedly empty")?;
        if message.arg0 != value {
            return Err("IPC circular FIFO order failed");
        }
    }

    if close(SENDER, write_cap) != Err(IpcError::PermissionDenied) {
        return Err("IPC allowed a delegated peer to close the endpoint");
    }
    let revoked = close(OWNER, root).map_err(|_| "IPC endpoint close failed")?;
    if revoked != 3 {
        return Err("IPC close did not revoke owner and delegated handles");
    }
    if send(SENDER, write_cap, 1, 0, 0) != Err(IpcError::InvalidHandle)
        || receive(RECEIVER, read_cap) != Err(IpcError::InvalidHandle)
    {
        return Err("IPC close left delegated capability usable");
    }

    let cleanup = create(OWNER).map_err(|_| "IPC cleanup endpoint creation failed")?;
    let peer = delegate(OWNER, cleanup, RECEIVER, CapRights::READ)
        .map_err(|_| "IPC cleanup delegation failed")?;
    send(OWNER, cleanup, 1, 0xCAFE, 0xBEEF).map_err(|_| "IPC cleanup queue setup failed")?;
    if close_owner(OWNER).map_err(|_| "IPC process-exit endpoint cleanup failed")? != 1 {
        return Err("IPC process-exit endpoint cleanup failed");
    }
    if receive(RECEIVER, peer) != Err(IpcError::EndpointClosed) {
        return Err("IPC process exit did not close and clear the endpoint");
    }
    let revoked = capability::revoke_owner(OWNER);
    if revoked != 2 {
        return Err("IPC process-exit capability cleanup failed");
    }
    if receive(RECEIVER, peer) != Err(IpcError::InvalidHandle) {
        return Err("IPC process exit left delegated capability active");
    }

    // Waiter registration is FIFO and is removed when a sender publishes a
    // message. These synthetic PIDs are not scheduler PCBs, so the wake is
    // deliberately queued for the timer-side stale-waiter cleanup path.
    let wait_root = create(OWNER).map_err(|_| "IPC wait endpoint creation failed")?;
    let wait_write = delegate(OWNER, wait_root, SENDER, CapRights::WRITE)
        .map_err(|_| "IPC wait WRITE delegation failed")?;
    let wait_read = delegate(OWNER, wait_root, RECEIVER, CapRights::READ)
        .map_err(|_| "IPC wait READ delegation failed")?;
    let object_id = register_waiter(RECEIVER, wait_read)
        .map_err(|_| "IPC waiter registration failed")?
        .ok_or("IPC empty endpoint did not register a waiter")?;
    if register_waiter(RECEIVER, wait_read)
        .map_err(|_| "IPC duplicate waiter registration failed")?
        != Some(object_id)
    {
        return Err("IPC duplicate waiter registration changed endpoint identity");
    }
    send(SENDER, wait_write, 1, 7, 9).map_err(|_| "IPC waiter send failed")?;
    if receive(RECEIVER, wait_read)
        .map_err(|_| "IPC waiter receive failed")?
        .is_none()
    {
        return Err("IPC waiter send did not leave a queued message");
    }
    close(OWNER, wait_root).map_err(|_| "IPC waiter endpoint cleanup failed")?;
    let _ = drain_pending_wakeups();
    input_fanout_self_test()?;
    crate::kprintln!("[INPUT-IPC] PASS: D37-C generation-safe subscriber churn, stale-capability rejection, broker restart, isolated queues and backpressure verified.");
    Ok(())
}
