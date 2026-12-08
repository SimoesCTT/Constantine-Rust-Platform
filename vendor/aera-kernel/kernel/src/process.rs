use crate::address_space::{AddressSpace, UserPageFlags};
use crate::idt::ExceptionFrame;
use core::arch::{asm, global_asm};
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

pub const MAX_PROCESSES: usize = 8;
pub const KERNEL_STACK_SIZE: usize = 16 * 1024;

// The GPU owns a persistent, kernel-owned TheLevel backing resource while
// its scanout is active. Ring-3 cleanup must return to this baseline rather
// than incorrectly requiring the global resource table to become empty.
static RING3_RESOURCE_BASELINE: AtomicUsize = AtomicUsize::new(0);
static SCHEDULER_SERVICE_PROCESSES: AtomicUsize = AtomicUsize::new(0);
static SLEEP_CALLS: AtomicUsize = AtomicUsize::new(0);
static SLEEP_WAKEUPS: AtomicUsize = AtomicUsize::new(0);
static IPC_WAIT_CALLS: AtomicUsize = AtomicUsize::new(0);
static IPC_WAIT_WAKEUPS: AtomicUsize = AtomicUsize::new(0);
static IDLE_ACCEPTANCE_REPORTED: AtomicBool = AtomicBool::new(false);
pub(crate) const MAX_SLEEP_TICKS: u64 = 60_000;

const USER_CODE_SELECTOR: u64 = 0x23;
const USER_DATA_SELECTOR: u64 = 0x1B;
const INITIAL_RFLAGS: u64 = 0x202; // Reserved bit 1 + IF: enable maskable IRQs in Ring-3.

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProcessState {
    Ready,
    Running,
    Blocked,
    Terminated,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CpuContext {
    pub r15: u64,
    pub r14: u64,
    pub r13: u64,
    pub r12: u64,
    pub r11: u64,
    pub r10: u64,
    pub r9: u64,
    pub r8: u64,
    pub rdi: u64,
    pub rsi: u64,
    pub rbp: u64,
    pub rbx: u64,
    pub rdx: u64,
    pub rcx: u64,
    pub rax: u64,
    pub rip: u64,
    pub cs: u64,
    pub rflags: u64,
    pub rsp: u64,
    pub ss: u64,
}

impl CpuContext {
    pub const fn new_user(entry: u64, user_stack: u64) -> Self {
        Self {
            r15: 0,
            r14: 0,
            r13: 0,
            r12: 0,
            r11: 0,
            r10: 0,
            r9: 0,
            r8: 0,
            rdi: 0,
            rsi: 0,
            rbp: 0,
            rbx: 0,
            rdx: 0,
            rcx: 0,
            rax: 0,
            rip: entry,
            cs: USER_CODE_SELECTOR,
            rflags: INITIAL_RFLAGS,
            rsp: user_stack,
            ss: USER_DATA_SELECTOR,
        }
    }
}

#[repr(C, align(16))]
pub struct KernelStack {
    bytes: [u8; KERNEL_STACK_SIZE],
}

impl KernelStack {
    pub const fn new() -> Self {
        Self {
            bytes: [0; KERNEL_STACK_SIZE],
        }
    }

    pub fn top(&self) -> u64 {
        self.bytes.as_ptr() as u64 + KERNEL_STACK_SIZE as u64
    }

    pub fn contains(&self, address: u64) -> bool {
        let start = self.bytes.as_ptr() as u64;
        address >= start && address < start + KERNEL_STACK_SIZE as u64
    }
}

pub struct ProcessControlBlock {
    pub pid: u64,
    pub state: ProcessState,
    pub context: CpuContext,
    /// Number of delivered Ring-3 timer ticks charged to this process.
    pub scheduler_ticks: u64,
    /// Number of times this process has been selected to run.
    pub scheduler_dispatches: u64,
    /// Number of times a timer IRQ preempted this process for another task.
    pub timer_preemptions: u64,
    /// Whether exit contributes to the two-process scheduler-service acceptance gate.
    /// Long-running scheduler workloads keep this enabled; short-lived service
    /// processes (input broker/clients) explicitly opt out.
    pub requires_scheduler_service: bool,
    /// Per-process 4096-byte, 64-byte-aligned XSAVE/FXSAVE state image.
    fpu_state: crate::fpu::FpuState,
    sleep_deadline: u64,
    sleep_armed: bool,
    ipc_wait_object: u64,
    ipc_wait_armed: bool,
    /// Linux x86-64 anonymous mmap search cursor (private to this process).
    linux_mmap_cursor: u64,
    /// Linux program break; heap mappings are tracked in this address space.
    linux_brk: u64,
    linux_fs_base: u64,
    address_space: AddressSpace,
    kernel_stack: KernelStack,
}

impl ProcessControlBlock {
    fn new(pid: u64, address_space: AddressSpace, entry: u64, user_stack: u64) -> Self {
        Self {
            pid,
            state: ProcessState::Ready,
            context: CpuContext::new_user(entry, user_stack),
            scheduler_ticks: 0,
            scheduler_dispatches: 0,
            timer_preemptions: 0,
            requires_scheduler_service: true,
            fpu_state: crate::fpu::initial_state(),
            sleep_deadline: 0,
            sleep_armed: false,
            ipc_wait_object: 0,
            ipc_wait_armed: false,
            linux_mmap_cursor: 0x1000_0000,
            linux_brk: 0x3000_0000,
            linux_fs_base: 0,
            address_space,
            kernel_stack: KernelStack::new(),
        }
    }

    pub fn kernel_stack_top(&self) -> u64 {
        self.kernel_stack.top()
    }

    pub fn owns_kernel_stack_address(&self, address: u64) -> bool {
        self.kernel_stack.contains(address)
    }

    pub fn address_space_root(&self) -> u64 {
        self.address_space.root_physical()
    }

    fn destroy_address_space(&mut self) -> Result<(), &'static str> {
        // GPU surfaces must be detached and unreferenced before TheLevel can
        // reclaim their backing pages. An uncertain device completion aborts
        // teardown and leaves the process/resources pinned for safety.
        self.sleep_armed = false;
        self.sleep_deadline = 0;
        self.ipc_wait_armed = false;
        self.ipc_wait_object = 0;
        crate::virtio_gpu::release_owner_surfaces(self.pid)?;
        // Shared TheLevel resources are independent of private address-space
        // frames and must be reclaimed through their own ownership manager.
        crate::thelevel_resources::release_owner(self.pid)?;
        self.address_space.destroy()?;
        // A terminating receiver must not leave a stale PID in another
        // endpoint's bounded wait list. Owned endpoints are closed next.
        crate::ipc::remove_waiter_pid(self.pid)
            .map_err(|_| "Process teardown could not remove IPC receiver waiters")?;
        let removed_client_subscriptions = crate::ipc::remove_input_subscriber(self.pid)
            .map_err(|_| "Process teardown could not remove input subscription")?;
        let removed_broker_subscriptions = crate::ipc::remove_input_broker(self.pid)
            .map_err(|_| "Process teardown could not remove broker subscriptions")?;
        if removed_client_subscriptions != 0 || removed_broker_subscriptions != 0 {
            crate::kprintln!(
                "[INPUT-LIFECYCLE] PID {} teardown: client_subscriptions_removed={}, broker_subscriptions_removed={}",
                self.pid, removed_client_subscriptions, removed_broker_subscriptions
            );
        }
        // Close kernel-owned IPC objects before revoking the process's root
        // capabilities; delegated descendants are invalidated by revoke_owner.
        crate::ipc::close_owner(self.pid)
            .map_err(|_| "Process teardown could not close owned IPC endpoints")?;
        let revoked = crate::capability::revoke_owner(self.pid);
        if revoked == 0 {
            return Err("Process teardown found no capability records to revoke");
        }
        self.state = ProcessState::Terminated;
        Ok(())
    }
}

pub struct ProcessManager {
    processes: [Option<ProcessControlBlock>; MAX_PROCESSES],
    next_pid: u64,
    current_pid: Option<u64>,
}

impl ProcessManager {
    const fn new() -> Self {
        Self {
            processes: [const { None }; MAX_PROCESSES],
            next_pid: 1,
            current_pid: None,
        }
    }

    pub fn create(
        &mut self,
        address_space: AddressSpace,
        entry: u64,
        user_stack: u64,
    ) -> Result<u64, (AddressSpace, &'static str)> {
        let Some(slot) = self.processes.iter().position(Option::is_none) else {
            return Err((address_space, "Process table is full"));
        };

        let Some(next_pid) = self.next_pid.checked_add(1) else {
            return Err((address_space, "PID space exhausted"));
        };

        let pid = self.next_pid;

        // Every new process receives the initial graphics-submit authority.
        // The grant is PID-bound and is revoked during address-space teardown.
        if crate::capability::grant(pid, abi::CapRights::GRAPHICS_SUBMIT).is_err() {
            return Err((address_space, "Unable to issue process graphics capability"));
        }

        self.processes[slot] = Some(ProcessControlBlock::new(
            pid,
            address_space,
            entry,
            user_stack,
        ));

        self.next_pid = next_pid;
        Ok(pid)
    }

    pub fn get(&self, pid: u64) -> Option<&ProcessControlBlock> {
        self.processes
            .iter()
            .filter_map(Option::as_ref)
            .find(|process| process.pid == pid)
    }

    pub fn get_mut(&mut self, pid: u64) -> Option<&mut ProcessControlBlock> {
        self.processes
            .iter_mut()
            .filter_map(Option::as_mut)
            .find(|process| process.pid == pid)
    }

    /// Atomically replace the current Linux process image while preserving its PID.
    /// The caller has interrupts disabled (Linux SYSCALL FMASK / manager guard).
    pub(crate) fn linux_exec_replace_current(
        &mut self,
        mut replacement: AddressSpace,
        entry: u64,
        user_stack: u64,
    ) -> Result<(), &'static str> {
        let pid = self.current_pid.ok_or("execve without a current process")?;
        let process = self
            .get_mut(pid)
            .ok_or("execve current process disappeared")?;

        process.address_space.deactivate()?;
        if let Err(error) = replacement.activate() {
            // Activation failed from the permanent kernel root; discard the
            // still-inactive candidate before restoring the old image.
            replacement.destroy()?;
            process.address_space.activate()?;
            return Err(error);
        }
        replacement.deactivate()?;

        if let Err(error) = process.address_space.destroy() {
            // The old image is still intact; restore it and discard the candidate.
            replacement.activate()?;
            replacement.deactivate()?;
            replacement.destroy()?;
            process.address_space.activate()?;
            return Err(error);
        }

        // At this point the old root is gone. A failure to activate the already
        // validated replacement is unrecoverable; never return to the old image.
        if let Err(error) = replacement.activate() {
            crate::kprintln!(
                "[LINUX-ABI] FATAL: execve replacement CR3 activation failed: {}",
                error
            );
            loop {
                unsafe {
                    asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }

        process.address_space = replacement;
        process.context = CpuContext::new_user(entry, user_stack);
        process.fpu_state = crate::fpu::initial_state();
        process.linux_mmap_cursor = 0x1000_0000;
        process.linux_brk = 0x3000_0000;
        process.linux_fs_base = 0;
        write_fs_base_msr(0);
        Ok(())
    }

    /// Linux x86-64 anonymous private mmap. File-backed mappings, MAP_FIXED,
    /// shared mappings and PROT_NONE are intentionally not accepted yet.
    pub(crate) fn linux_mmap_current(
        &mut self,
        hint: u64,
        length: u64,
        prot: u64,
        flags: u64,
        fd: u64,
        offset: u64,
    ) -> Result<u64, i64> {
        const PAGE: u64 = 4096;
        const USER_END: u64 = 0x0000_8000_0000_0000;
        const MMAP_END: u64 = 0x2000_0000;
        if length == 0 || prot & !7 != 0 || prot == 0 || (prot & 2 != 0 && prot & 4 != 0) {
            return Err(-22); // EINVAL
        }
        if flags != 0x22 || fd != u64::MAX || offset != 0 {
            return Err(-38); // ENOSYS for unsupported mapping modes
        }
        let rounded = length.checked_add(PAGE - 1).ok_or(-22)? & !(PAGE - 1);
        let pid = self.current_pid.ok_or(-3)?;
        let process = self.get_mut(pid).ok_or(-3)?;
        let mut candidate = if hint >= 0x1000_0000 && hint < MMAP_END && hint & (PAGE - 1) == 0 {
            hint
        } else {
            process.linux_mmap_cursor
        };
        let mut found = None;
        while candidate
            .checked_add(rounded)
            .is_some_and(|end| end <= MMAP_END && end < USER_END)
        {
            let mut free = true;
            let mut page = candidate;
            while page < candidate + rounded {
                if crate::paging::inspect_root(process.address_space.root_physical(), page)
                    .is_some()
                {
                    free = false;
                    break;
                }
                page += PAGE;
            }
            if free {
                found = Some(candidate);
                break;
            }
            candidate = candidate.checked_add(PAGE).ok_or(-12)?;
        }
        let start = found.ok_or(-12)?;
        let page_flags = crate::address_space::UserPageFlags {
            writable: prot & 2 != 0,
            executable: prot & 4 != 0,
        };
        let mut mapped = 0u64;
        while mapped < rounded {
            if process
                .address_space
                .map_zeroed_user_page(start + mapped, page_flags)
                .is_err()
            {
                let mut rollback = 0;
                while rollback < mapped {
                    let _ = process.address_space.release_user_page(start + rollback);
                    rollback += PAGE;
                }
                return Err(-12); // ENOMEM
            }
            mapped += PAGE;
        }
        process.linux_mmap_cursor = start.saturating_add(rounded).saturating_add(PAGE);
        if process.linux_mmap_cursor >= MMAP_END {
            process.linux_mmap_cursor = 0x1000_0000;
        }
        Ok(start)
    }

    /// Linux munmap for ranges previously mapped into the current process.
    pub(crate) fn linux_munmap_current(&mut self, address: u64, length: u64) -> Result<(), i64> {
        const PAGE: u64 = 4096;
        const USER_END: u64 = 0x0000_8000_0000_0000;
        if address < PAGE || address & (PAGE - 1) != 0 || length == 0 {
            return Err(-22);
        }
        let rounded = length.checked_add(PAGE - 1).ok_or(-22)? & !(PAGE - 1);
        let end = address.checked_add(rounded).ok_or(-22)?;
        if end > USER_END {
            return Err(-22);
        }
        let pid = self.current_pid.ok_or(-3)?;
        let process = self.get_mut(pid).ok_or(-3)?;
        let mut page = address;
        while page < end {
            if crate::paging::inspect_root(process.address_space.root_physical(), page).is_none() {
                return Err(-22);
            }
            page += PAGE;
        }
        page = address;
        while page < end {
            process
                .address_space
                .release_user_page(page)
                .map_err(|_| -12i64)?;
            page += PAGE;
        }
        Ok(())
    }

    /// Apply Linux mprotect to an already mapped range in the current process.
    pub(crate) fn linux_mprotect_current(
        &mut self,
        address: u64,
        length: u64,
        prot: u64,
    ) -> Result<(), i64> {
        const PAGE: u64 = 4096;
        const USER_END: u64 = 0x0000_8000_0000_0000;
        if address < PAGE
            || address & (PAGE - 1) != 0
            || length == 0
            || prot & !7 != 0
            || (prot & 2 != 0 && prot & 4 != 0)
        {
            return Err(-22);
        }
        let rounded = length.checked_add(PAGE - 1).ok_or(-22)? & !(PAGE - 1);
        let end = address.checked_add(rounded).ok_or(-22)?;
        if end > USER_END {
            return Err(-22);
        }
        let pid = self.current_pid.ok_or(-3)?;
        let process = self.get_mut(pid).ok_or(-3)?;
        let mut page = address;
        while page < end {
            if crate::paging::inspect_root(process.address_space.root_physical(), page).is_none() {
                return Err(-12);
            }
            page += PAGE;
        }
        page = address;
        while page < end {
            process
                .address_space
                .protect_user_page(page, prot)
                .map_err(|_| -22i64)?;
            page += PAGE;
        }
        Ok(())
    }

    pub(crate) fn linux_set_fs_base_current(&mut self, base: u64) -> Result<(), i64> {
        const USER_END: u64 = 0x0000_8000_0000_0000;
        if base >= USER_END {
            return Err(-22);
        }
        let pid = self.current_pid.ok_or(-3)?;
        let process = self.get_mut(pid).ok_or(-3)?;
        process.linux_fs_base = base;
        write_fs_base_msr(base);
        Ok(())
    }

    pub(crate) fn linux_get_fs_base_current(&self) -> Result<u64, i64> {
        let pid = self.current_pid.ok_or(-3)?;
        self.get(pid).map(|process| process.linux_fs_base).ok_or(-3)
    }

    /// Linux brk query/update. The heap occupies a dedicated non-overlapping
    /// range; failed growth leaves the previous break unchanged.
    pub(crate) fn linux_brk_current(&mut self, requested: u64) -> u64 {
        const PAGE: u64 = 4096;
        const HEAP_BASE: u64 = 0x3000_0000;
        const HEAP_LIMIT: u64 = 0x4000_0000;
        let Some(pid) = self.current_pid else {
            return 0;
        };
        let Some(process) = self.get_mut(pid) else {
            return 0;
        };
        let old = process.linux_brk;
        if requested == 0 {
            return old;
        }
        if requested < HEAP_BASE || requested >= HEAP_LIMIT {
            return old;
        }
        let old_end = old.saturating_add(PAGE - 1) & !(PAGE - 1);
        let new_end = requested.saturating_add(PAGE - 1) & !(PAGE - 1);
        if new_end > old_end {
            let mut page = old_end;
            while page < new_end {
                if process
                    .address_space
                    .map_zeroed_user_page(
                        page,
                        crate::address_space::UserPageFlags {
                            writable: true,
                            executable: false,
                        },
                    )
                    .is_err()
                {
                    let mut rollback = old_end;
                    while rollback < page {
                        let _ = process.address_space.release_user_page(rollback);
                        rollback += PAGE;
                    }
                    return old;
                }
                page += PAGE;
            }
        } else if new_end < old_end {
            let mut page = new_end;
            while page < old_end {
                if process.address_space.release_user_page(page).is_err() {
                    return old;
                }
                page += PAGE;
            }
        }
        process.linux_brk = requested;
        requested
    }

    // Publish the selected process identity while the scheduler's caller has
    // local interrupts disabled. The caller then installs this process's RSP0
    // and CR3 before returning to the selected frame.
    pub fn mark_running(&mut self, pid: u64) -> Result<(), &'static str> {
        let process = self.get(pid).ok_or("Process does not exist")?;

        if process.state != ProcessState::Ready {
            return Err("Only a Ready process can be scheduled");
        }

        if let Some(previous_pid) = self.current_pid {
            if previous_pid != pid {
                if let Some(previous) = self.get_mut(previous_pid) {
                    if previous.state == ProcessState::Running {
                        previous.state = ProcessState::Ready;
                    }
                }
            }
        }

        let selected = self.get_mut(pid).unwrap();
        selected.state = ProcessState::Running;
        selected.scheduler_dispatches = selected.scheduler_dispatches.saturating_add(1);
        let fs_base = selected.linux_fs_base;
        self.current_pid = Some(pid);
        write_fs_base_msr(fs_base);
        crate::cpu::set_current_process_id(pid)?;
        Ok(())
    }

    // Call only after execution has left this process's kernel stack.
    pub fn detach_current(&mut self, pid: u64) -> Result<(), &'static str> {
        if self.current_pid != Some(pid) {
            return Err("Process is not the current process");
        }

        self.current_pid = None;
        write_fs_base_msr(0);
        crate::cpu::set_current_kernel_thread_id(0)?;
        Ok(())
    }

    fn wake_ipc_waiter(&mut self, pid: u64, object_id: u64) -> Result<bool, &'static str> {
        let Some(process) = self.get_mut(pid) else {
            return Ok(false);
        };
        if process.state != ProcessState::Blocked
            || !process.ipc_wait_armed
            || process.ipc_wait_object != object_id
        {
            return Ok(false);
        }
        process.ipc_wait_armed = false;
        process.ipc_wait_object = 0;
        process.state = ProcessState::Ready;
        Ok(true)
    }

    pub fn terminate(&mut self, pid: u64) -> Result<(), &'static str> {
        if self.current_pid == Some(pid) {
            return Err("Switch away from the process before termination");
        }

        let process = self.get_mut(pid).ok_or("Process does not exist")?;

        if process.state == ProcessState::Terminated {
            return Err("Process is already terminated");
        }

        process.destroy_address_space()
    }

    pub fn reap(&mut self, pid: u64) -> Result<(), &'static str> {
        if self.current_pid == Some(pid) {
            return Err("Cannot reap the current process");
        }

        let Some(slot) = self.processes.iter().position(|entry| {
            entry.as_ref().is_some_and(|process| {
                process.pid == pid && process.state == ProcessState::Terminated
            })
        }) else {
            return Err("No terminated process with this PID");
        };

        self.processes[slot] = None;
        Ok(())
    }

    pub fn count(&self) -> usize {
        self.processes
            .iter()
            .filter(|entry| entry.is_some())
            .count()
    }

    pub fn current_pid(&self) -> Option<u64> {
        self.current_pid
    }

    fn slot_index(&self, pid: u64) -> Option<usize> {
        self.processes
            .iter()
            .position(|entry| entry.as_ref().is_some_and(|process| process.pid == pid))
    }

    pub fn first_ready(&self) -> Option<u64> {
        self.processes
            .iter()
            .filter_map(Option::as_ref)
            .find(|process| process.state == ProcessState::Ready)
            .map(|process| process.pid)
    }

    pub fn next_ready_after(&self, current_pid: u64) -> Option<u64> {
        let current_slot = self.slot_index(current_pid)?;
        self.next_ready_after_slot(current_slot)
    }

    pub fn has_armed_sleepers(&self) -> bool {
        self.processes
            .iter()
            .filter_map(Option::as_ref)
            .any(|process| process.state == ProcessState::Blocked && process.sleep_armed)
    }

    pub fn next_ready_after_slot(&self, current_slot: usize) -> Option<u64> {
        if current_slot >= MAX_PROCESSES {
            return None;
        }

        for offset in 1..MAX_PROCESSES {
            let slot = (current_slot + offset) % MAX_PROCESSES;

            if let Some(process) = self.processes[slot].as_ref() {
                if process.state == ProcessState::Ready {
                    return Some(process.pid);
                }
            }
        }

        None
    }

    /// Move expired timer-blocked processes back to Ready. This is bounded by
    /// MAX_PROCESSES and performs no allocation or device I/O.
    fn wake_expired(&mut self, now: u64) -> usize {
        let mut awakened = 0usize;
        for slot in self.processes.iter_mut() {
            let Some(process) = slot.as_mut() else {
                continue;
            };
            if process.state == ProcessState::Blocked
                && process.sleep_armed
                && now.wrapping_sub(process.sleep_deadline) < (1u64 << 63)
            {
                process.sleep_armed = false;
                process.sleep_deadline = 0;
                process.state = ProcessState::Ready;
                awakened += 1;
            }
        }
        awakened
    }
}

/// Charge one delivered timer tick to the currently running Ring-3 process.
/// This executes from IRQ0 with IF clear and uses only the fixed process table.
pub(crate) fn account_timer_tick() -> Result<(), &'static str> {
    with_process_manager(|manager| -> Result<(), &'static str> {
        let pid = manager
            .current_pid()
            .ok_or("Timer tick has no current process")?;
        if crate::cpu::current_process_id() != pid || crate::cpu::current_kernel_thread_id() != 0 {
            return Err("CPU-local execution owner disagrees with Ring-3 timer target");
        }
        let process = manager
            .get_mut(pid)
            .ok_or("Timer tick process disappeared")?;
        if process.state != ProcessState::Running {
            return Err("Timer tick process is not Running");
        }
        process.scheduler_ticks = process.scheduler_ticks.saturating_add(1);
        Ok(())
    })?
}

/// Wake any process whose absolute PIT-tick deadline has elapsed. Called from
/// IRQ0 with IF clear; the fixed process table makes this bounded and safe for
/// the current single-core scheduler model.
pub(crate) fn wake_sleepers(now: u64) -> Result<usize, &'static str> {
    let awakened = with_process_manager(|manager| manager.wake_expired(now))?;
    if awakened != 0 {
        SLEEP_WAKEUPS.fetch_add(awakened, Ordering::AcqRel);
    }
    crate::ipc::drain_pending_wakeups().map_err(|_| "Pending IPC close wakeup drain failed")?;
    Ok(awakened)
}

/// Wake a Ring-3 process parked in blocking IPC receive. Endpoint identity
/// prevents a stale send/close notification from waking a process that has
/// since waited on a different endpoint.
pub(crate) fn wake_ipc_waiter(pid: u64, object_id: u64) -> Result<bool, &'static str> {
    let awakened = with_process_manager(|manager| manager.wake_ipc_waiter(pid, object_id))??;
    if awakened {
        IPC_WAIT_WAKEUPS.fetch_add(1, Ordering::AcqRel);
    }
    Ok(awakened)
}

pub(crate) fn ipc_wait_summary() -> (usize, usize) {
    (
        IPC_WAIT_CALLS.load(Ordering::Acquire),
        IPC_WAIT_WAKEUPS.load(Ordering::Acquire),
    )
}

pub(crate) fn sleep_summary() -> (usize, usize) {
    (
        SLEEP_CALLS.load(Ordering::Acquire),
        SLEEP_WAKEUPS.load(Ordering::Acquire),
    )
}

/// Save the assembly-captured extended-state image into the currently running PCB.
pub(crate) fn save_current_fpu_state(
    source: *const crate::fpu::FpuState,
) -> Result<(), &'static str> {
    if source.is_null() {
        return Err("FPU save source is null");
    }
    with_process_manager(|manager| {
        let pid = manager
            .current_pid()
            .ok_or("FPU save has no current process")?;
        if crate::cpu::current_process_id() != pid || crate::cpu::current_kernel_thread_id() != 0 {
            return Err("CPU-local execution owner disagrees with Ring-3 FPU save target");
        }
        let process = manager.get_mut(pid).ok_or("FPU save process disappeared")?;
        unsafe {
            core::ptr::copy_nonoverlapping(source, core::ptr::addr_of_mut!(process.fpu_state), 1);
        }
        Ok(())
    })?
}

/// Resolve a returned Ring-3 interrupt frame to its owning permanent PCB.
/// PCB slots and their inline stacks are stationary for the process lifetime.
pub(crate) fn fpu_state_ptr_for_frame(
    frame: *mut ExceptionFrame,
) -> Result<*const crate::fpu::FpuState, &'static str> {
    let address = frame as u64;
    with_process_manager(|manager| {
        for slot in manager.processes.iter() {
            let Some(process) = slot.as_ref() else {
                continue;
            };
            if process.owns_kernel_stack_address(address) {
                return Ok(core::ptr::addr_of!(process.fpu_state));
            }
        }
        Err("Ring-3 return frame is not owned by a process kernel stack")
    })?
}

/// IA32_FS_BASE is process state for the Linux x86-64 personality. GS remains
/// reserved for AERA's per-CPU entry machinery and is never user-controlled.
#[inline]
fn write_fs_base_msr(value: u64) {
    unsafe {
        core::arch::asm!(
            "wrmsr",
            in("ecx") 0xC000_0100u32,
            in("eax") value as u32,
            in("edx") (value >> 32) as u32,
            options(nostack, preserves_flags)
        );
    }
}

/// Return the PID of the process currently executing at CPL3.
/// Validate that a target PID currently names a live process. Endpoint capability
/// delegation uses this to avoid creating grants for nonexistent/recycled slots.
pub(crate) fn is_live_pid(pid: u64) -> bool {
    if pid == 0 {
        return false;
    }
    with_process_manager(|manager| {
        manager
            .get(pid)
            .map(|process| process.state != ProcessState::Terminated)
            .unwrap_or(false)
    })
    .unwrap_or(false)
}

pub(crate) fn current_pid() -> Result<u64, &'static str> {
    let cpu_pid = crate::cpu::current_process_id();
    with_process_manager(|manager| {
        let manager_pid = manager
            .current_pid()
            .ok_or("No process is currently running")?;
        if cpu_pid != manager_pid {
            return Err("CPU-local process identity disagrees with the process manager");
        }
        Ok(manager_pid)
    })?
}

// Convert the hardware/ISR frame into the process's persistent context.
fn save_context(process: &mut ProcessControlBlock, frame: &ExceptionFrame) {
    process.context = CpuContext {
        r15: frame.r15,
        r14: frame.r14,
        r13: frame.r13,
        r12: frame.r12,
        r11: frame.r11,
        r10: frame.r10,
        r9: frame.r9,
        r8: frame.r8,
        rdi: frame.rdi,
        rsi: frame.rsi,
        rbp: frame.rbp,
        rbx: frame.rbx,
        rdx: frame.rdx,
        rcx: frame.rcx,
        rax: frame.rax,
        rip: frame.rip,
        cs: frame.cs,
        rflags: frame.rflags,
        rsp: frame.rsp,
        ss: frame.ss,
    };
}

// Construct the exact frame consumed by isr_common's register pops and IRETQ.
fn build_interrupt_frame(process: &mut ProcessControlBlock) -> *mut ExceptionFrame {
    let context = process.context;
    let frame_address = process.kernel_stack_top() - core::mem::size_of::<ExceptionFrame>() as u64;
    let frame = frame_address as *mut ExceptionFrame;

    unsafe {
        frame.write(ExceptionFrame {
            r15: context.r15,
            r14: context.r14,
            r13: context.r13,
            r12: context.r12,
            r11: context.r11,
            r10: context.r10,
            r9: context.r9,
            r8: context.r8,
            rdi: context.rdi,
            rsi: context.rsi,
            rbp: context.rbp,
            rdx: context.rdx,
            rcx: context.rcx,
            rbx: context.rbx,
            rax: context.rax,
            vector: 0x80,
            error_code: 0,
            rip: context.rip,
            cs: context.cs,
            rflags: context.rflags,
            rsp: context.rsp,
            ss: context.ss,
        });
    }

    frame
}

// Permanent storage: PCBs and their inline kernel stacks never move.
static mut PROCESS_MANAGER: ProcessManager = ProcessManager::new();

/// Access the permanent process manager with interrupts disabled.
///
/// Recursive access is rejected. This is a single-core guard, not an SMP lock.
static PROCESS_MANAGER_BORROWED: AtomicBool = AtomicBool::new(false);

pub fn with_process_manager<R>(
    callback: impl FnOnce(&mut ProcessManager) -> R,
) -> Result<R, &'static str> {
    let interrupt_flags: u64;

    unsafe {
        asm!(
            "pushfq",
            "pop {}",
            "cli",
            out(reg) interrupt_flags,
        );
    }

    if PROCESS_MANAGER_BORROWED
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        if interrupt_flags & (1 << 9) != 0 {
            unsafe {
                asm!("sti", options(nomem, nostack));
            }
        }
        return Err("Process manager is already borrowed");
    }

    let result = unsafe { callback(&mut *core::ptr::addr_of_mut!(PROCESS_MANAGER)) };

    PROCESS_MANAGER_BORROWED.store(false, Ordering::Release);

    if interrupt_flags & (1 << 9) != 0 {
        unsafe {
            asm!("sti", options(nomem, nostack));
        }
    }

    Ok(result)
}

/// Mark a process as a service workload that is not part of the two-process
/// scheduler benchmark acceptance gate. The flag is set while the manager is
/// exclusively borrowed, before the process is dispatched.
pub fn exempt_scheduler_service(pid: u64) -> Result<(), &'static str> {
    with_process_manager(|manager| {
        let process = manager
            .get_mut(pid)
            .ok_or("Cannot set scheduler role for an unknown process")?;
        process.requires_scheduler_service = false;
        Ok(())
    })?
}

/// Validate the permanent process manager and all reserved PCB stack slots.
///
/// Call after NXE is enabled and kernel memory protections are installed.
/// The supplied root must be the permanent kernel PML4 physical address.
pub fn validate_kernel_storage(kernel_root: u64) -> Result<usize, &'static str> {
    const PAGE_SIZE: u64 = 4096;

    if KERNEL_STACK_SIZE % 16 != 0 {
        return Err("Kernel stack size is not 16-byte aligned");
    }

    let start = core::ptr::addr_of!(PROCESS_MANAGER) as u64;
    let size = core::mem::size_of::<ProcessManager>() as u64;

    if start == 0 || size == 0 {
        return Err("Invalid process manager storage range");
    }

    let end = start
        .checked_add(size)
        .ok_or("Process manager storage range overflow")?;

    let mut page = start & !(PAGE_SIZE - 1);
    let page_end = end
        .checked_add(PAGE_SIZE - 1)
        .ok_or("Process manager page range overflow")?
        & !(PAGE_SIZE - 1);

    let mut checked = 0usize;

    while page < page_end {
        let mapping = crate::paging::inspect_root(kernel_root, page)
            .ok_or("Process manager contains an unmapped page")?;

        if !mapping.writable {
            return Err("Process manager storage is not writable");
        }

        if mapping.user {
            return Err("Process manager storage is user-accessible");
        }

        if mapping.executable {
            return Err("Process manager storage is executable");
        }

        checked += 1;
        page = page
            .checked_add(PAGE_SIZE)
            .ok_or("Process manager page iteration overflow")?;
    }

    Ok(checked)
}

// First-process lifecycle test. This prepares a process but does not execute it.
const PROCESS_TEST_ENTRY: u64 = 0x0040_0000;
const PROCESS_TEST_STACK_PAGE: u64 = 0x0080_1000;
const PROCESS_TEST_STACK_TOP: u64 = 0x0080_2000;

fn discard_test_space(mut space: AddressSpace, original_error: &'static str) -> &'static str {
    match space.destroy() {
        Ok(()) => original_error,
        Err(cleanup_error) => cleanup_error,
    }
}

fn create_lifecycle_test_space() -> Result<AddressSpace, &'static str> {
    let mut space = AddressSpace::create_kernel()?;

    if let Err(error) = space.map_zeroed_user_page(
        PROCESS_TEST_ENTRY,
        UserPageFlags {
            writable: false,
            executable: true,
        },
    ) {
        return Err(discard_test_space(space, error));
    }

    if let Err(error) = space.map_zeroed_user_page(
        PROCESS_TEST_STACK_PAGE,
        UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        return Err(discard_test_space(space, error));
    }

    Ok(space)
}

fn insert_lifecycle_test_process(space: AddressSpace) -> Result<u64, (AddressSpace, &'static str)> {
    let mut pending_space = Some(space);

    let operation = with_process_manager(|manager| {
        let candidate = pending_space
            .take()
            .expect("Lifecycle test address-space ownership violated");

        match manager.create(candidate, PROCESS_TEST_ENTRY, PROCESS_TEST_STACK_TOP) {
            Ok(pid) => Ok(pid),
            Err((returned_space, error)) => {
                pending_space = Some(returned_space);
                Err(error)
            }
        }
    });

    match operation {
        Ok(Ok(pid)) => Ok(pid),
        Ok(Err(error)) | Err(error) => Err((
            pending_space
                .take()
                .expect("Lifecycle test lost address-space ownership"),
            error,
        )),
    }
}

fn create_lifecycle_test_process() -> Result<u64, &'static str> {
    let space = create_lifecycle_test_space()?;

    match insert_lifecycle_test_process(space) {
        Ok(pid) => Ok(pid),
        Err((space, error)) => Err(discard_test_space(space, error)),
    }
}

fn test_process_table_capacity_and_reuse() -> Result<(), &'static str> {
    let baseline = with_process_manager(|manager| manager.count())?;

    if baseline != 0 {
        return Err("Process table was not empty before capacity test");
    }

    // Track every successfully created PID, including unexpected successes.
    let mut tracked_pids = [0u64; MAX_PROCESSES + 2];
    let mut tracked_count = 0usize;

    let test_result = (|| -> Result<(), &'static str> {
        let mut pids = [0u64; MAX_PROCESSES];
        let mut slots = [0usize; MAX_PROCESSES];

        for index in 0..MAX_PROCESSES {
            let pid = create_lifecycle_test_process()?;

            tracked_pids[tracked_count] = pid;
            tracked_count += 1;
            pids[index] = pid;

            if index > 0 && pid != pids[index - 1] + 1 {
                return Err("Process PIDs were not monotonically increasing");
            }

            slots[index] = with_process_manager(|manager| {
                if manager.count() != index + 1 {
                    return Err("Process table count incorrect while filling");
                }

                manager
                    .slot_index(pid)
                    .ok_or("Created process has no table slot")
            })??;
        }

        // A ninth simultaneous process must be rejected.
        let ninth_space = create_lifecycle_test_space()?;

        match insert_lifecycle_test_process(ninth_space) {
            Err((mut space, "Process table is full")) => {
                space.destroy()?;
            }
            Err((space, error)) => {
                return Err(discard_test_space(space, error));
            }
            Ok(pid) => {
                tracked_pids[tracked_count] = pid;
                tracked_count += 1;
                return Err("Process table accepted a ninth simultaneous process");
            }
        }

        let state_test = with_process_manager(|manager| {
            manager
                .get_mut(pids[1])
                .ok_or("Process disappeared during Blocked-state test")?
                .state = ProcessState::Blocked;

            let blocked_result = manager.mark_running(pids[1]);

            manager
                .get_mut(pids[1])
                .ok_or("Process disappeared while restoring Ready state")?
                .state = ProcessState::Ready;

            if blocked_result.is_ok() {
                return Err("Blocked process was incorrectly scheduled");
            }

            manager.terminate(pids[0])?;

            if manager.mark_running(pids[0]).is_ok() {
                return Err("Terminated process was incorrectly scheduled");
            }

            if manager.terminate(pids[0]).is_ok() {
                return Err("Repeated process termination was accepted");
            }

            manager.reap(pids[0])?;

            if manager.reap(pids[0]).is_ok() {
                return Err("Repeated process reaping was accepted");
            }

            if manager.count() != MAX_PROCESSES - 1 {
                return Err("Process count incorrect after first reaping");
            }

            Ok(())
        });

        state_test??;

        let replacement_pid = create_lifecycle_test_process()?;
        tracked_pids[tracked_count] = replacement_pid;
        tracked_count += 1;

        let replacement_check = with_process_manager(|manager| {
            if replacement_pid != pids[MAX_PROCESSES - 1] + 1 {
                return Err("Failed creation consumed a PID or PID was reused");
            }

            if manager.slot_index(replacement_pid) != Some(slots[0]) {
                return Err("Reaped PCB slot was not reused");
            }

            if manager.count() != MAX_PROCESSES {
                return Err("Process table count incorrect after slot reuse");
            }

            Ok(())
        });

        replacement_check??;
        Ok(())
    })();

    // Always attempt cleanup, even when an earlier assertion fails.
    let cleanup = with_process_manager(|manager| {
        let mut first_error = None;

        for pid in tracked_pids.iter().take(tracked_count).copied() {
            let Some(state) = manager.get(pid).map(|process| process.state) else {
                continue;
            };

            if state != ProcessState::Terminated {
                if let Err(error) = manager.terminate(pid) {
                    if first_error.is_none() {
                        first_error = Some(error);
                    }
                    continue;
                }
            }

            if let Err(error) = manager.reap(pid) {
                if first_error.is_none() {
                    first_error = Some(error);
                }
            }
        }

        if let Some(error) = first_error {
            return Err(error);
        }

        if manager.count() != baseline {
            return Err("Process table count not restored after stress test");
        }

        Ok(())
    });

    let cleanup_result = match cleanup {
        Ok(result) => result,
        Err(error) => Err(error),
    };

    match (test_result, cleanup_result) {
        (Err(test_error), Err(cleanup_error)) => {
            crate::kprintln!(
                "[PROCESS] FATAL: Stress-test cleanup also failed: {}",
                cleanup_error
            );
            Err(test_error)
        }
        (Err(test_error), Ok(())) => Err(test_error),
        (Ok(()), Err(cleanup_error)) => Err(cleanup_error),
        (Ok(()), Ok(())) => {
            crate::kprintln!(
                "[PROCESS] PASS: All {} PCB slots filled and ninth process rejected.",
                MAX_PROCESSES
            );
            crate::kprintln!(
                "[PROCESS] PASS: Blocked/terminated scheduling and repeated cleanup rejected."
            );
            crate::kprintln!("[PROCESS] PASS: PCB slot 0 reused with a new PID.");
            crate::kprintln!(
                "[PROCESS] PASS: All stress-test address spaces destroyed and PCBs reaped."
            );
            Ok(())
        }
    }
}

pub fn test_lifecycle() -> Result<(), &'static str> {
    // Address-space destruction and process-manager access require IF=0.
    unsafe {
        asm!("cli", options(nomem, nostack));
    }

    let baseline = with_process_manager(|manager| manager.count())?;

    let mut space = AddressSpace::create_kernel()?;

    if let Err(error) = space.map_zeroed_user_page(
        PROCESS_TEST_ENTRY,
        UserPageFlags {
            writable: false,
            executable: true,
        },
    ) {
        return Err(discard_test_space(space, error));
    }

    if let Err(error) = space.map_zeroed_user_page(
        PROCESS_TEST_STACK_PAGE,
        UserPageFlags {
            writable: true,
            executable: false,
        },
    ) {
        return Err(discard_test_space(space, error));
    }

    let root = space.root_physical();

    let code_mapping = match crate::paging::inspect_root(root, PROCESS_TEST_ENTRY) {
        Some(mapping) => mapping,
        None => {
            return Err(discard_test_space(
                space,
                "Process entry page is not mapped",
            ));
        }
    };

    if !code_mapping.user || code_mapping.writable || !code_mapping.executable {
        return Err(discard_test_space(
            space,
            "Process entry permissions are incorrect",
        ));
    }

    let stack_mapping = match crate::paging::inspect_root(root, PROCESS_TEST_STACK_PAGE) {
        Some(mapping) => mapping,
        None => {
            return Err(discard_test_space(
                space,
                "Process user stack is not mapped",
            ));
        }
    };

    if !stack_mapping.user || !stack_mapping.writable || stack_mapping.executable {
        return Err(discard_test_space(
            space,
            "Process user stack permissions are incorrect",
        ));
    }

    // Keep ownership recoverable if manager access is rejected.
    let mut pending_space = Some(space);

    let creation = with_process_manager(|manager| {
        let candidate = pending_space
            .take()
            .ok_or("Process address space was already consumed")?;

        match manager.create(candidate, PROCESS_TEST_ENTRY, PROCESS_TEST_STACK_TOP) {
            Ok(pid) => Ok(pid),
            Err((returned_space, error)) => {
                pending_space = Some(returned_space);
                Err(error)
            }
        }
    });

    let pid = match creation {
        Ok(Ok(pid)) => pid,
        Ok(Err(error)) | Err(error) => {
            if let Some(space) = pending_space.take() {
                return Err(discard_test_space(space, error));
            }
            return Err(error);
        }
    };

    // Verify the PCB, initial user context, private root and kernel stack.
    let verification = with_process_manager(|manager| {
        let process = manager
            .get(pid)
            .ok_or("New process is missing from the process table")?;

        let stack_top = process.kernel_stack_top();

        if process.pid != pid
            || process.state != ProcessState::Ready
            || process.context.rip != PROCESS_TEST_ENTRY
            || process.context.rsp != PROCESS_TEST_STACK_TOP
            || process.context.cs != USER_CODE_SELECTOR
            || process.context.ss != USER_DATA_SELECTOR
            || process.context.rflags != INITIAL_RFLAGS
            || process.address_space_root() != root
            || root == crate::address_space::kernel_root()?
            || stack_top == 0
            || stack_top & 0xF != 0
            || !process.owns_kernel_stack_address(stack_top - 1)
            || process.owns_kernel_stack_address(stack_top)
            || manager.count() != baseline + 1
        {
            return Err("New process PCB or resource validation failed");
        }

        Ok(())
    });

    let verification_error = match verification {
        Ok(Ok(())) => None,
        Ok(Err(error)) | Err(error) => Some(error),
    };

    if let Some(error) = verification_error {
        let cleanup = with_process_manager(|manager| {
            if manager.get(pid).is_some() {
                manager.terminate(pid)?;
                manager.reap(pid)?;
            }
            Ok(())
        });

        match cleanup {
            Ok(Ok(())) => {}
            Ok(Err(cleanup_error)) | Err(cleanup_error) => {
                return Err(cleanup_error);
            }
        }

        return Err(error);
    }

    // Termination destroys the inactive address space; reaping releases the PCB.
    let lifecycle = with_process_manager(|manager| {
        manager.terminate(pid)?;

        let process = manager
            .get(pid)
            .ok_or("Terminated process disappeared before reaping")?;

        if process.state != ProcessState::Terminated {
            return Err("Process did not enter the terminated state");
        }

        manager.reap(pid)?;

        if manager.get(pid).is_some() {
            return Err("Reaped process remains in the process table");
        }

        if manager.count() != baseline {
            return Err("Process table count was not restored");
        }

        Ok(())
    });

    lifecycle??;

    test_process_table_capacity_and_reuse()?;

    Ok(())
}

/// Save the yielding process and select the next Ready process.
/// Called from int 0x80 with interrupts disabled and the current address
/// space active. Returns the frame that the ISR must restore.
pub(crate) fn schedule_yield(
    frame: &mut ExceptionFrame,
) -> Result<*mut ExceptionFrame, &'static str> {
    let current_frame = frame as *mut ExceptionFrame;
    frame.rax = 0;
    crate::timer::reset_quantum();

    with_process_manager(|manager| -> Result<*mut ExceptionFrame, &'static str> {
        let current_pid = manager
            .current_pid()
            .ok_or("Yield requested without a current process")?;

        let next_pid = manager.next_ready_after(current_pid);

        {
            let current = manager
                .get_mut(current_pid)
                .ok_or("Current process is missing")?;

            if current.state != ProcessState::Running {
                return Err("Current process is not Running");
            }

            if !current.owns_kernel_stack_address(current_frame as u64) {
                return Err("Yield frame is outside the current kernel stack");
            }

            // With no other runnable process, Yield is a successful no-op.
            let Some(_) = next_pid else {
                crate::kprintln!(
                    "[SCHED] PID {} yielded with no other Ready process; continuing.",
                    current_pid
                );
                return Ok(current_frame);
            };

            save_context(current, frame);
            current.address_space.deactivate()?;
            current.state = ProcessState::Ready;
        }

        manager.detach_current(current_pid)?;

        let next_pid = next_pid.ok_or("Scheduler lost its selected process")?;
        manager.mark_running(next_pid)?;

        let next_stack_top = manager
            .get(next_pid)
            .ok_or("Selected process disappeared")?
            .kernel_stack_top();

        unsafe {
            crate::gdt::set_ring0_stack_top(next_stack_top)?;
        }
        crate::cpu::validate_execution_context(next_pid, 0, next_stack_top)?;

        let next_frame = {
            let next = manager
                .get_mut(next_pid)
                .ok_or("Selected process disappeared before activation")?;

            next.address_space.activate()?;
            build_interrupt_frame(next)
        };

        Ok(next_frame)
    })?
}

/// Park the current Ring-3 receiver and retry its `RecvIpcWait` instruction
/// after a matching endpoint notification. The ABI wrapper emits `int 0x80`
/// (two bytes); rewinding RIP causes the syscall to revalidate the destination
/// and dequeue only after the message is actually present.
pub(crate) fn schedule_ipc_wait(
    frame: &mut ExceptionFrame,
    object_id: u64,
) -> Result<*mut ExceptionFrame, &'static str> {
    if frame.cs & 0x03 != 3 || object_id == 0 || frame.rip < 2 {
        return Err("Blocking IPC receive has an invalid user frame or endpoint");
    }
    let current_frame = frame as *mut ExceptionFrame;
    frame.rip -= 2;
    frame.rax = abi::Syscall::RecvIpcWait as u64;
    crate::timer::reset_quantum();

    let (next_frame, entered_idle) = with_process_manager(
        |manager| -> Result<(*mut ExceptionFrame, bool), &'static str> {
            let current_pid = manager
                .current_pid()
                .ok_or("Blocking IPC receive has no current process")?;
            let next_pid = manager.next_ready_after(current_pid);
            {
                let current = manager
                    .get_mut(current_pid)
                    .ok_or("Blocking IPC receiver disappeared")?;
                if current.state != ProcessState::Running
                    || !current.owns_kernel_stack_address(current_frame as u64)
                {
                    return Err("Blocking IPC receive frame/process state is invalid");
                }
                save_context(current, frame);
                current.ipc_wait_object = object_id;
                current.ipc_wait_armed = true;
                current.state = ProcessState::Blocked;
                current.address_space.deactivate()?;
            }
            manager.detach_current(current_pid)?;
            if let Some(next_pid) = next_pid {
                manager.mark_running(next_pid)?;
                let next_stack_top = manager
                    .get(next_pid)
                    .ok_or("IPC wait peer disappeared")?
                    .kernel_stack_top();
                unsafe {
                    crate::gdt::set_ring0_stack_top(next_stack_top)?;
                }
                crate::cpu::validate_execution_context(next_pid, 0, next_stack_top)?;
                let next_frame = {
                    let next = manager
                        .get_mut(next_pid)
                        .ok_or("IPC wait peer disappeared before activation")?;
                    next.address_space.activate()?;
                    build_interrupt_frame(next)
                };
                Ok((next_frame, false))
            } else {
                unsafe {
                    crate::gdt::set_ring0_stack_top(idle_stack_top())?;
                }
                crate::cpu::validate_execution_context(0, 0, idle_stack_top())?;
                Ok((build_idle_frame(), true))
            }
        },
    )??;

    IPC_WAIT_CALLS.fetch_add(1, Ordering::AcqRel);
    if entered_idle {
        crate::cpu::record_idle_entry();
    }
    Ok(next_frame)
}

pub(crate) enum SleepScheduleError {
    Fatal(&'static str),
}

/// Block the current Ring-3 process until an absolute PIT-tick deadline.
/// If no peer is Ready, switch to the dedicated kernel idle context. IRQ0
/// wakes the process and switches directly from idle to its saved Ring-3 frame.
pub(crate) fn schedule_sleep(
    frame: &mut ExceptionFrame,
    sleep_ticks: u64,
) -> Result<*mut ExceptionFrame, SleepScheduleError> {
    if frame.cs & 0x03 != 3 {
        return Err(SleepScheduleError::Fatal(
            "Sleep syscall did not originate at CPL3",
        ));
    }
    if sleep_ticks == 0 || sleep_ticks > MAX_SLEEP_TICKS {
        return Err(SleepScheduleError::Fatal(
            "Sleep duration is outside supported bounds",
        ));
    }

    let current_frame = frame as *mut ExceptionFrame;
    let deadline = crate::timer::ticks().wrapping_add(sleep_ticks);
    frame.rax = 0;

    let result = with_process_manager(
        |manager| -> Result<(*mut ExceptionFrame, bool), SleepScheduleError> {
            let current_pid = manager.current_pid().ok_or(SleepScheduleError::Fatal(
                "Sleep requested without a current process",
            ))?;
            let next_pid = manager.next_ready_after(current_pid);

            {
                let current = manager
                    .get_mut(current_pid)
                    .ok_or(SleepScheduleError::Fatal("Sleeping process disappeared"))?;
                if current.state != ProcessState::Running {
                    return Err(SleepScheduleError::Fatal(
                        "Only a Running process may sleep",
                    ));
                }
                if !current.owns_kernel_stack_address(current_frame as u64) {
                    return Err(SleepScheduleError::Fatal(
                        "Sleep frame is outside the current kernel stack",
                    ));
                }
                save_context(current, frame);
                current.sleep_deadline = deadline;
                current.sleep_armed = true;
                current.state = ProcessState::Blocked;
                current
                    .address_space
                    .deactivate()
                    .map_err(SleepScheduleError::Fatal)?;
            }

            manager
                .detach_current(current_pid)
                .map_err(SleepScheduleError::Fatal)?;

            if let Some(next_pid) = next_pid {
                manager
                    .mark_running(next_pid)
                    .map_err(SleepScheduleError::Fatal)?;
                let next_stack_top = manager
                    .get(next_pid)
                    .ok_or(SleepScheduleError::Fatal("Selected wake-peer disappeared"))?
                    .kernel_stack_top();
                unsafe {
                    crate::gdt::set_ring0_stack_top(next_stack_top)
                        .map_err(SleepScheduleError::Fatal)?;
                }
                crate::cpu::validate_execution_context(next_pid, 0, next_stack_top)
                    .map_err(SleepScheduleError::Fatal)?;
                let next_frame = {
                    let next = manager.get_mut(next_pid).ok_or(SleepScheduleError::Fatal(
                        "Selected wake-peer disappeared before activation",
                    ))?;
                    next.address_space
                        .activate()
                        .map_err(SleepScheduleError::Fatal)?;
                    build_interrupt_frame(next)
                };
                Ok((next_frame, false))
            } else {
                // No runnable peer: install the permanent idle stack before
                // returning a same-CPL kernel frame from the syscall interrupt.
                unsafe {
                    crate::gdt::set_ring0_stack_top(idle_stack_top())
                        .map_err(SleepScheduleError::Fatal)?;
                }
                crate::cpu::validate_execution_context(0, 0, idle_stack_top())
                    .map_err(SleepScheduleError::Fatal)?;
                Ok((build_idle_frame(), true))
            }
        },
    );

    match result {
        Ok(Ok((next_frame, entered_idle))) => {
            crate::timer::reset_quantum();
            SLEEP_CALLS.fetch_add(1, Ordering::AcqRel);
            if entered_idle {
                crate::cpu::record_idle_entry();
            }
            Ok(next_frame)
        }
        Ok(Err(error)) => Err(error),
        Err(error) => Err(SleepScheduleError::Fatal(error)),
    }
}

/// Called for a hardware IRQ received while executing the kernel idle loop.
/// If a timer has made a process Ready, activate its address space and return
/// its saved Ring-3 frame; otherwise resume the interrupted idle instruction.
pub(crate) fn schedule_from_idle(
    frame: &mut ExceptionFrame,
) -> Result<*mut ExceptionFrame, &'static str> {
    if frame.cs & 0x03 != 0 {
        return Err("Idle dispatch received a non-kernel interrupt frame");
    }
    let idle_frame = frame as *mut ExceptionFrame;
    // with_process_manager returns Result<R, _>, and this callback itself
    // returns Result<*mut ExceptionFrame, _>; propagate both error layers.
    let selected = with_process_manager(|manager| -> Result<*mut ExceptionFrame, &'static str> {
        if manager.current_pid().is_some() {
            return Ok(idle_frame);
        }
        let Some(next_pid) = manager.first_ready() else {
            return Ok(idle_frame);
        };
        manager.mark_running(next_pid)?;
        let next_stack_top = manager
            .get(next_pid)
            .ok_or("Idle-selected process disappeared")?
            .kernel_stack_top();
        unsafe {
            crate::gdt::set_ring0_stack_top(next_stack_top)?;
        }
        crate::cpu::validate_execution_context(next_pid, 0, next_stack_top)?;
        let next_frame = {
            let next = manager
                .get_mut(next_pid)
                .ok_or("Idle-selected process disappeared before activation")?;
            next.address_space.activate()?;
            build_interrupt_frame(next)
        };
        Ok(next_frame)
    })??;

    if selected != idle_frame {
        crate::timer::reset_quantum();
    } else {
        // The interrupt did not make a process runnable. Re-publish the idle
        // state before returning to the STI;HLT loop; the next interrupt entry
        // will atomically consume it and account the wakeup.
        crate::cpu::mark_idle_sleeping();
    }
    let (entries, wakeups) = crate::cpu::idle_accounting();
    // Idle may already have been entered and awakened by earlier blocking
    // paths (for example SleepTicks/IPC wait). Do not require this to be the
    // first global wakeup: accept once the permanent idle entry has occurred
    // and at least one real IRQ has returned from HLT.
    if entries > 0 && wakeups > 0 && !IDLE_ACCEPTANCE_REPORTED.swap(true, Ordering::AcqRel) {
        crate::kprintln!(
            "[SCHED] Idle sleep entries: {}, IRQ wakeups: {}",
            entries,
            wakeups
        );
        crate::kprintln!(
            "[SCHED] PASS: Permanent no-runnable-process idle context and IRQ wakeup verified."
        );
    }
    Ok(selected)
}

pub(crate) fn idle_sleep_summary() -> (usize, usize) {
    let (entries, wakeups) = crate::cpu::idle_accounting();
    (entries as usize, wakeups as usize)
}

/// Timer-driven Ring-3 preemption. Unlike schedule_yield, this path must
/// preserve the interrupted RAX value exactly: the frame is a hardware
/// interrupt frame, not a syscall return frame. The ISR restores whichever
/// complete frame this function returns.
pub(crate) fn schedule_preempt(
    frame: &mut ExceptionFrame,
) -> Result<*mut ExceptionFrame, &'static str> {
    let current_frame = frame as *mut ExceptionFrame;

    if frame.cs & 0x03 != 3 {
        return Err("Timer preemption requested for a non-Ring-3 frame");
    }

    with_process_manager(|manager| -> Result<*mut ExceptionFrame, &'static str> {
        let current_pid = manager
            .current_pid()
            .ok_or("Timer interrupt arrived without a current process")?;
        let Some(next_pid) = manager.next_ready_after(current_pid) else {
            return Ok(current_frame);
        };

        {
            let current = manager
                .get_mut(current_pid)
                .ok_or("Current process is missing during timer preemption")?;
            if current.state != ProcessState::Running {
                return Err("Timer-preempted process is not Running");
            }
            if !current.owns_kernel_stack_address(current_frame as u64) {
                return Err("Timer interrupt frame is outside the current kernel stack");
            }
            current.timer_preemptions = current.timer_preemptions.saturating_add(1);

            // Save all GPRs and the complete user IRET state, including RAX
            // and IF. The address-space switch happens only after validation.
            save_context(current, frame);
            current.address_space.deactivate()?;
            current.state = ProcessState::Ready;
        }

        manager.detach_current(current_pid)?;
        manager.mark_running(next_pid)?;

        let next_stack_top = manager
            .get(next_pid)
            .ok_or("Selected process disappeared during timer preemption")?
            .kernel_stack_top();

        unsafe {
            crate::gdt::set_ring0_stack_top(next_stack_top)?;
        }
        crate::cpu::validate_execution_context(next_pid, 0, next_stack_top)?;

        let next_frame = {
            let next = manager
                .get_mut(next_pid)
                .ok_or("Selected process disappeared before CR3 activation")?;
            next.address_space.activate()?;
            build_interrupt_frame(next)
        };

        Ok(next_frame)
    })?
}

/// Check whether an interrupt frame belongs to the current process's
/// permanent kernel stack.
pub(crate) fn is_current_kernel_stack_address(address: u64) -> bool {
    with_process_manager(|manager| {
        manager
            .current_pid()
            .and_then(|pid| manager.get(pid))
            .is_some_and(|process| process.owns_kernel_stack_address(address))
    })
    .unwrap_or(false)
}

// Dedicated kernel-owned stack for process-exit cleanup.
// It is separate from every PCB and therefore survives reaping.
static mut PROCESS_EXIT_STACK: KernelStack = KernelStack::new();
// D23-G: the idle stack is owned by the GS-selected CpuLocal record. It is
// permanent and private to that logical CPU, so an IRQ can leave idle without
// borrowing an exiting or sleeping process stack.
fn idle_stack_top() -> u64 {
    crate::cpu::current().idle_stack_top()
}

fn build_idle_frame() -> *mut ExceptionFrame {
    let top = idle_stack_top();
    let frame = (top - core::mem::size_of::<ExceptionFrame>() as u64) as *mut ExceptionFrame;
    let idle_entry = aera_idle_loop as *const () as u64;
    unsafe {
        frame.write(ExceptionFrame {
            r15: 0,
            r14: 0,
            r13: 0,
            r12: 0,
            r11: 0,
            r10: 0,
            r9: 0,
            r8: 0,
            rdi: 0,
            rsi: 0,
            rbp: 0,
            rdx: 0,
            rcx: 0,
            rbx: 0,
            rax: 0,
            vector: 0x20,
            error_code: 0,
            rip: idle_entry,
            cs: 0x08,
            rflags: 0x02,
            // Same-CPL IRETQ does not pop RSP/SS.
            rsp: top - 16,
            ss: 0x10,
        });
    }
    frame
}

global_asm!(
    ".section .text",
    ".global aera_process_exit_trampoline",
    "aera_process_exit_trampoline:",
    "cli",
    "mov rsp, rdi",
    "and rsp, -16",
    "call aera_process_exit_cleanup",
    "ud2",
    // Dedicated kernel idle context. IF is enabled only around HLT; the
    // interrupt gate clears IF on entry and the loop disables it again before
    // repeating. The IRQ dispatcher may return a Ring-3 process frame instead.
    ".global aera_idle_loop",
    "aera_idle_loop:",
    "sti",
    "hlt",
    "cli",
    "jmp aera_idle_loop",
    // Restore a complete ISR frame using the current CPU-local FPU selector.
    // The restore offset is shared with idt.rs through the CpuLocal assembly ABI.
    ".global aera_resume_frame",
    "aera_resume_frame:",
    "mov r8, qword ptr gs:[{restore_offset}]",
    "mov rax, qword ptr [rip + AERA_XSAVE_ENABLED]",
    "test rax, rax",
    "jz 1f",
    "mov eax, dword ptr [rip + AERA_XSAVE_MASK]",
    "mov edx, dword ptr [rip + AERA_XSAVE_MASK + 4]",
    "xrstor64 [r8]",
    "jmp 2f",
    "1:",
    "fxrstor64 [r8]",
    "2:",
    "mov rsp, rdi",
    "pop r15",
    "pop r14",
    "pop r13",
    "pop r12",
    "pop r11",
    "pop r10",
    "pop r9",
    "pop r8",
    "pop rdi",
    "pop rsi",
    "pop rbp",
    "pop rdx",
    "pop rcx",
    "pop rbx",
    "pop rax",
    "add rsp, 16",
    "iretq",
    restore_offset = const crate::cpu::CPU_LOCAL_FPU_RESTORE_OFFSET,
);

extern "C" {
    fn aera_process_exit_trampoline() -> !;
    fn aera_idle_loop() -> !;
    fn aera_resume_frame(frame: *mut ExceptionFrame) -> !;
}

/// Return the cleanup stack and trampoline addresses for a managed process.
pub(crate) fn exit_target() -> Result<(u64, u64), &'static str> {
    let has_current = with_process_manager(|manager| manager.current_pid().is_some())?;

    if !has_current {
        return Err("Exit requested without a current process");
    }

    let stack_top = core::ptr::addr_of!(PROCESS_EXIT_STACK) as u64 + KERNEL_STACK_SIZE as u64;

    let trampoline = aera_process_exit_trampoline as *const () as u64;

    Ok((stack_top, trampoline))
}

/// Activate a managed process and enter it at CPL3.
pub(crate) fn run(pid: u64) -> ! {
    unsafe {
        asm!("cli", options(nomem, nostack));
    }

    let resource_baseline = match crate::thelevel_resources::active_count() {
        Ok(count) => count,
        Err(error) => {
            crate::kprintln!(
                "[THELEVEL] FATAL: Cannot capture Ring-3 resource baseline: {}",
                error
            );
            loop {
                unsafe {
                    asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    };
    RING3_RESOURCE_BASELINE.store(resource_baseline, Ordering::SeqCst);
    crate::kprintln!(
        "[THELEVEL] Ring-3 resource baseline: {} active kernel/system resource(s).",
        resource_baseline
    );

    let boot_stack_top = crate::gdt::ring0_stack_top();

    let setup = with_process_manager(
        |manager| -> Result<(*mut ExceptionFrame, u64), &'static str> {
            manager.mark_running(pid)?;

            let (stack_top, entry) = {
                let process = manager
                    .get(pid)
                    .ok_or("Process disappeared before launch")?;

                (process.kernel_stack_top(), process.context.rip)
            };

            if let Err(error) = unsafe { crate::gdt::set_ring0_stack_top(stack_top) } {
                if let Some(process) = manager.get_mut(pid) {
                    process.state = ProcessState::Ready;
                }
                manager.detach_current(pid)?;
                return Err(error);
            }
            crate::cpu::validate_execution_context(pid, 0, stack_top)?;

            let activation = manager
                .get_mut(pid)
                .ok_or("Process disappeared during launch")?
                .address_space
                .activate();

            if let Err(error) = activation {
                unsafe {
                    crate::gdt::set_ring0_stack_top(boot_stack_top)?;
                }

                if let Some(process) = manager.get_mut(pid) {
                    process.state = ProcessState::Ready;
                }

                manager.detach_current(pid)?;
                return Err(error);
            }

            let frame = {
                let process = manager
                    .get_mut(pid)
                    .ok_or("Process disappeared while building its frame")?;
                build_interrupt_frame(process)
            };

            Ok((frame, entry))
        },
    );

    let (frame, entry) = match setup {
        Ok(Ok(value)) => value,
        Ok(Err(error)) | Err(error) => {
            crate::kprintln!("[PROCESS] Launch failed: {}", error);
            loop {
                unsafe {
                    asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    };

    crate::kprintln!("[PROCESS] Entering PID {} at {:#018x}", pid, entry);
    if let Err(error) = crate::fpu::select_restore_for_frame(frame) {
        crate::kprintln!(
            "[FPU] FATAL: initial process state selection failed: {}",
            error
        );
        loop {
            unsafe {
                asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }

    unsafe {
        aera_resume_frame(frame);
    }
}

/// Runs on PROCESS_EXIT_STACK, never on the exiting process's stack.
#[no_mangle]
pub extern "C" fn aera_process_exit_cleanup() -> ! {
    unsafe {
        asm!("cli", options(nomem, nostack));
    }

    let result = with_process_manager(
        |manager| -> Result<(u64, Option<*mut ExceptionFrame>), &'static str> {
            let pid = manager
                .current_pid()
                .ok_or("No current process during exit")?;

            // Capture the slot before reaping so round-robin order survives
            // removal of the exiting PCB.
            let current_slot = manager
                .slot_index(pid)
                .ok_or("Exiting process has no process-table slot")?;

            // Preserve per-process scheduler evidence before the PCB is reaped.
            if let Some(process) = manager.get(pid) {
                crate::kprintln!(
                    "[SCHED] PID {} accounting: ticks={}, dispatches={}, timer_preemptions={}",
                    pid,
                    process.scheduler_ticks,
                    process.scheduler_dispatches,
                    process.timer_preemptions
                );
                if process.requires_scheduler_service {
                    if process.scheduler_ticks == 0
                        || process.scheduler_dispatches < 2
                        || process.timer_preemptions == 0
                    {
                        return Err("Process did not receive timer-driven scheduler service");
                    }
                    SCHEDULER_SERVICE_PROCESSES.fetch_add(1, Ordering::AcqRel);
                } else {
                    crate::kprintln!(
                        "[SCHED] PID {} is a short-lived service process; scheduler benchmark acceptance is not required.",
                        pid
                    );
                }
            }

            // The trampoline is already executing on this permanent stack.
            // Keep TSS.RSP0 valid before the exiting PCB can be reaped.
            let exit_stack_top =
                core::ptr::addr_of!(PROCESS_EXIT_STACK) as u64 + KERNEL_STACK_SIZE as u64;

            manager
                .get_mut(pid)
                .ok_or("Exiting process disappeared")?
                .address_space
                .deactivate()?;

            unsafe {
                crate::gdt::set_ring0_stack_top(exit_stack_top)?;
            }

            manager.detach_current(pid)?;
            manager.terminate(pid)?;
            manager.reap(pid)?;

            let Some(next_pid) = manager.next_ready_after_slot(current_slot) else {
                if manager.has_armed_sleepers() {
                    // The exiting process was the last runnable task, but one
                    // or more timed sleepers remain. Idle until IRQ0 wakes one.
                    unsafe {
                        crate::gdt::set_ring0_stack_top(idle_stack_top())?;
                    }
                    crate::cpu::validate_execution_context(0, 0, idle_stack_top())?;
                    crate::cpu::record_idle_entry();
                    return Ok((pid, Some(build_idle_frame())));
                }
                return Ok((pid, None));
            };

            manager.mark_running(next_pid)?;
            crate::timer::reset_quantum();

            let next_stack_top = manager
                .get(next_pid)
                .ok_or("Next process disappeared")?
                .kernel_stack_top();

            unsafe {
                crate::gdt::set_ring0_stack_top(next_stack_top)?;
            }
            crate::cpu::validate_execution_context(next_pid, 0, next_stack_top)?;

            let next_frame = {
                let next = manager
                    .get_mut(next_pid)
                    .ok_or("Next process disappeared before activation")?;

                next.address_space.activate()?;
                build_interrupt_frame(next)
            };

            Ok((pid, Some(next_frame)))
        },
    );

    match result {
        Ok(Ok((pid, Some(next_frame)))) => {
            crate::usermode::on_process_reaped(pid);
            crate::kprintln!(
                "[PROCESS] PID {} exited and was reaped; scheduling next runnable context.",
                pid
            );

            if let Err(error) = crate::fpu::select_restore_for_frame(next_frame) {
                crate::kprintln!(
                    "[FPU] FATAL: next process state selection failed: {}",
                    error
                );
                loop {
                    unsafe {
                        asm!("cli; hlt", options(nomem, nostack));
                    }
                }
            }
            unsafe {
                aera_resume_frame(next_frame);
            }
        }
        Ok(Ok((pid, None))) => {
            crate::usermode::on_process_reaped(pid);
            let summary = crate::syscall::test_summary();
            let graphics_summary = crate::syscall::graphics_summary();
            let ipc_summary = crate::syscall::ipc_summary();
            let input_ipc_summary = crate::syscall::input_ipc_summary();
            let remaining_resources =
                crate::thelevel_resources::active_count().unwrap_or(usize::MAX);
            let resource_baseline = RING3_RESOURCE_BASELINE.load(Ordering::SeqCst);
            let process_resources_remaining = remaining_resources.checked_sub(resource_baseline);

            crate::kprintln!(
                "[PROCESS] PASS: PID {} address space destroyed and PCB reaped.",
                pid
            );

            crate::kprintln!(
                "[THELEVEL] Ring-3 results: alloc={}, release={}, stale-reject={}, process_remaining={}, global_active={}, baseline={}",
                summary.5,
                summary.6,
                summary.7,
                process_resources_remaining.unwrap_or(usize::MAX),
                remaining_resources,
                resource_baseline
            );

            crate::kprintln!(
                "[COPPERLIST] Ring-3 results: sync={}, submit={}, rejected={}",
                graphics_summary.0,
                graphics_summary.1,
                graphics_summary.2
            );
            crate::kprintln!(
                "[INPUT-IPC] Ring-3 delivery totals: delivered={}, dropped={}",
                input_ipc_summary.0,
                input_ipc_summary.1
            );
            let timer_ticks = crate::timer::ticks();
            let timer_preemptions = crate::timer::preemptions();
            let timer_preemption_failures = crate::timer::preemption_failures();
            let (sleep_calls, sleep_wakeups) = sleep_summary();
            let (ipc_wait_calls, ipc_wait_wakeups) = ipc_wait_summary();
            let (idle_entries, idle_wakeups) = idle_sleep_summary();
            crate::kprintln!(
                "[SCHED] Timed sleep calls: {}, deadline wakeups: {}",
                sleep_calls,
                sleep_wakeups
            );
            crate::kprintln!(
                "[SCHED] Idle sleep entries: {}, IRQ wakeups: {}",
                idle_entries,
                idle_wakeups
            );
            crate::kprintln!(
                "[IPC-WAIT] Blocking receive parks: {}, endpoint wakeups: {}",
                ipc_wait_calls,
                ipc_wait_wakeups
            );
            let ipc_wait_ok = ipc_wait_calls >= 1 && ipc_wait_wakeups >= 1;
            if ipc_wait_ok {
                crate::kprintln!("[IPC-WAIT] PASS: Ring-3 receiver parked on an empty endpoint, timer sender woke it, and syscall retry delivered the validated message.");
            } else {
                crate::kprintln!(
                    "[IPC-WAIT] FAIL: Blocking receive park/wakeup counts are insufficient."
                );
            }
            crate::kprintln!("[TIMER] Delivered PIT ticks: {}", timer_ticks);
            crate::kprintln!(
                "[SCHED] Timer-driven process switches: {}",
                timer_preemptions
            );
            crate::kprintln!(
                "[SCHED] Timer preemption failures: {}",
                timer_preemption_failures
            );
            let (cpu_ticks, quantum_elapsed, cpu_preemptions, cpu_preemption_failures) =
                crate::cpu::scheduler_accounting();
            crate::kprintln!(
                "[CPU] Scheduler accounting: logical_id={}, ticks={}, quantum_progress={}/{}, preemptions={}, failures={}",
                crate::cpu::current().logical_id().unwrap_or(u32::MAX),
                cpu_ticks,
                quantum_elapsed,
                crate::timer::quantum_ticks(),
                cpu_preemptions,
                cpu_preemption_failures
            );
            let serviced_processes = SCHEDULER_SERVICE_PROCESSES.load(Ordering::Acquire);
            crate::kprintln!(
                "[SCHED] Processes with timer service: {} / 2",
                serviced_processes
            );

            // Report each acceptance domain independently. A syscall-counter
            // mismatch must not falsely label healthy TheLevel/GPU state as a
            // resource leak, and vice versa.
            let thelevel_ok = process_resources_remaining == Some(0)
                && summary.5 == 3
                && summary.6 == 2
                && summary.7 == 1;
            // The broker and input clients legitimately poll syscalls while
            // servicing input. Their lifetime and QEMU timing make the global
            // invocation total variable; retain a generous runaway guard and
            // exact checks for the deterministic error/resource outcomes.
            let syscall_ok = (100_000..=10_000_000).contains(&summary.0)
                && (2..=64).contains(&summary.1)
                && summary.2 == 2
                && summary.3 == 2
                && summary.4 == 2
                && summary.5 == 3
                && summary.6 == 2
                && summary.7 == 1;
            let ipc_ok = ipc_summary == (1, 1, 1, 1);
            let copperlist_ok = graphics_summary == (1, 4, 2);
            let cpu_accounting_ok = cpu_ticks == timer_ticks
                && cpu_preemptions == timer_preemptions
                && cpu_preemption_failures == timer_preemption_failures
                && quantum_elapsed < crate::timer::quantum_ticks();
            let timer_ok = timer_ticks > 0
                && timer_preemptions > 0
                && timer_preemption_failures == 0
                && serviced_processes == 2
                && cpu_accounting_ok;
            if cpu_accounting_ok {
                crate::kprintln!("[CPU] PASS: Per-CPU scheduler ticks, quantum state and preemption counters match the BSP scheduler totals.");
            } else {
                crate::kprintln!("[CPU] FAIL: Per-CPU scheduler accounting diverged from the active scheduler totals.");
            }
            let sleep_ok = sleep_calls >= 2 && sleep_wakeups >= 2;
            // The permanent idle context is entered after this report.  Its
            // entry/wakeup acceptance is emitted from the idle IRQ path below,
            // once both transitions have actually occurred.

            if thelevel_ok {
                crate::kprintln!(
                    "[THELEVEL] PASS: Ring-3 allocation, release, stale-handle rejection and process-exit cleanup verified."
                );
            } else {
                crate::kprintln!(
                    "[THELEVEL] FAIL: Resource accounting mismatch (process_remaining={}, global_active={}, baseline={}, alloc={}, release={}, stale-reject={}).",
                    process_resources_remaining.unwrap_or(usize::MAX),
                    remaining_resources,
                    resource_baseline,
                    summary.5,
                    summary.6,
                    summary.7
                );
            }

            if syscall_ok {
                crate::kprintln!(
                    "[SYSCALL] PASS: Two processes completed all syscall tests: {:?}",
                    summary
                );
            } else {
                crate::kprintln!(
                    "[SYSCALL] FAIL: Unexpected aggregate syscall totals: {:?}",
                    summary
                );
            }

            if ipc_ok {
                crate::kprintln!(
                    "[IPC-SYSCALL] PASS: Ring-3 SendIpc/RecvIpc, kernel-stamped sender/receiver identity, empty-queue WouldBlock, and fault-safe copy-out verified."
                );
            } else {
                crate::kprintln!(
                    "[IPC-SYSCALL] FAIL: Unexpected Ring-3 IPC syscall totals: {:?}",
                    ipc_summary
                );
            }

            if copperlist_ok {
                crate::kprintln!(
                    "[COPPERLIST] PASS: Ring-3 staging-buffer ownership, malformed/foreign-owner rejection, Fill, overlapping Copy, Present, managed-surface create/PresentSurface/destroy, and synchronous fences verified."
                );
            } else {
                crate::kprintln!(
                    "[COPPERLIST] FAIL: Unexpected Ring-3 graphics totals: {:?}",
                    graphics_summary
                );
            }

            if timer_ok {
                crate::kprintln!("[SCHED] PASS: Timer-driven Ring-3 preemption and round-robin scheduling verified.");
            } else {
                crate::kprintln!("[SCHED] FAIL: Timer/preemption acceptance failed (ticks={}, switches={}, failures={}, serviced={}/2).", timer_ticks, timer_preemptions, timer_preemption_failures, serviced_processes);
            }
            if sleep_ok {
                crate::kprintln!(
                    "[SCHED] PASS: Deadline-based Ring-3 sleep and timer wakeup verified."
                );
            } else {
                crate::kprintln!(
                    "[SCHED] FAIL: Deadline sleep/wakeup acceptance failed (calls={}, wakeups={}).",
                    sleep_calls,
                    sleep_wakeups
                );
            }
            crate::kprintln!(
                "[SCHED] Idle accounting before permanent idle: entries={}, IRQ wakeups={}",
                idle_entries,
                idle_wakeups
            );

            crate::kprintln!("[SCHED] Entering permanent kernel idle context.");
            unsafe {
                if let Err(error) = crate::gdt::set_ring0_stack_top(idle_stack_top()) {
                    crate::kprintln!("[SCHED] FATAL: cannot install idle stack: {}", error);
                    loop {
                        asm!("cli; hlt", options(nomem, nostack));
                    }
                }
                if let Err(error) = crate::cpu::validate_execution_context(0, 0, idle_stack_top()) {
                    crate::kprintln!("[SCHED] FATAL: idle execution-context mismatch: {}", error);
                    loop {
                        asm!("cli; hlt", options(nomem, nostack));
                    }
                }
                let idle_frame = build_idle_frame();
                if let Err(error) = crate::fpu::select_restore_for_frame(idle_frame) {
                    crate::kprintln!("[FPU] FATAL: idle state selection failed: {}", error);
                    loop {
                        asm!("cli; hlt", options(nomem, nostack));
                    }
                }
                // Count the permanent no-runnable-process context before its
                // first STI/HLT. The first interrupt is accounted in
                // schedule_from_idle(), even when no process becomes Ready.
                crate::cpu::mark_idle_sleeping();
                aera_resume_frame(idle_frame);
            }
        }
        Ok(Err(error)) | Err(error) => {
            crate::kprintln!("[PROCESS] FATAL: Exit cleanup failed: {}", error);
        }
    }

    loop {
        unsafe {
            asm!("cli; hlt", options(nomem, nostack));
        }
    }
}
