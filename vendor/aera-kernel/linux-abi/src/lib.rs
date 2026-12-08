#![no_std]
//! Linux x86-64 userspace ABI constants and wire layouts for AERA.
//!
//! This crate deliberately contains no syscall dispatcher. Kernel-side
//! translation, pointer validation, process semantics and capability policy
//! are separate implementation milestones.

pub const LINUX_X86_64_SYSCALL_ABI: &str = "linux-x86_64";
pub const LINUX_SYSCALL_MAX_ERRNO: u64 = 4095;
pub const LINUX_AT_FDCWD: i32 = -100;
pub const LINUX_MAP_FAILED: isize = -1;
pub const LINUX_PROT_NONE: u64 = 0;
pub const LINUX_PROT_READ: u64 = 1;
pub const LINUX_PROT_WRITE: u64 = 2;
pub const LINUX_PROT_EXEC: u64 = 4;
pub const LINUX_MAP_PRIVATE: u64 = 0x02;
pub const LINUX_MAP_ANONYMOUS: u64 = 0x20;
pub const LINUX_ARCH_SET_FS: u64 = 0x1002;
pub const LINUX_ARCH_GET_FS: u64 = 0x1003;

/// Linux x86-64 syscall numbers. Values follow the x86-64 syscall table.
#[repr(u64)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Syscall {
    Read = 0,
    Write = 1,
    Open = 2,
    Close = 3,
    Stat = 4,
    Fstat = 5,
    Lstat = 6,
    Poll = 7,
    Lseek = 8,
    Mmap = 9,
    Mprotect = 10,
    Munmap = 11,
    Brk = 12,
    RtSigaction = 13,
    RtSigprocmask = 14,
    Ioctl = 16,
    Pread64 = 17,
    Access = 21,
    Pipe = 22,
    Select = 23,
    SchedYield = 24,
    Mremap = 25,
    Msync = 26,
    Nanosleep = 35,
    Getpid = 39,
    Socket = 41,
    Connect = 42,
    Accept = 43,
    Sendto = 44,
    Recvfrom = 45,
    Sendmsg = 46,
    Recvmsg = 47,
    Shutdown = 48,
    Bind = 49,
    Listen = 50,
    Getsockname = 51,
    Getpeername = 52,
    Socketpair = 53,
    Clone = 56,
    Fork = 57,
    Vfork = 58,
    Execve = 59,
    Exit = 60,
    Wait4 = 61,
    Kill = 62,
    Uname = 63,
    Fcntl = 72,
    Fsync = 74,
    Getcwd = 79,
    Chdir = 80,
    Rename = 82,
    Mkdir = 83,
    Rmdir = 84,
    Unlink = 87,
    Readlink = 89,
    Chmod = 90,
    Getuid = 102,
    Getgid = 104,
    Geteuid = 107,
    Getegid = 108,
    Getppid = 110,
    Getpgrp = 111,
    ArchPrctl = 158,
    SetTidAddress = 218,
    Futex = 202,
    ClockGettime = 228,
    ExitGroup = 231,
    Openat = 257,
    Newfstatat = 262,
    SetRobustList = 273,
    Prlimit64 = 302,
    Getrandom = 318,
    Statx = 332,
}

/// Linux syscall return values in [-4095, -1] encode -errno.
#[inline]
pub const fn is_error_return(value: i64) -> bool {
    value < 0 && value >= -(LINUX_SYSCALL_MAX_ERRNO as i64)
}

/// x86-64 Linux syscall register convention: rax number/result; rdi,rsi,rdx,
/// r10,r8,r9 arguments. This record is descriptive, not a saved trap frame.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SyscallArgs {
    pub number: u64,
    pub arg0: u64,
    pub arg1: u64,
    pub arg2: u64,
    pub arg3: u64,
    pub arg4: u64,
    pub arg5: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Timespec {
    pub tv_sec: i64,
    pub tv_nsec: i64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Utsname {
    pub sysname: [u8; 65],
    pub nodename: [u8; 65],
    pub release: [u8; 65],
    pub version: [u8; 65],
    pub machine: [u8; 65],
    pub domainname: [u8; 65],
}

impl Default for Utsname {
    fn default() -> Self {
        Self {
            sysname: [0; 65],
            nodename: [0; 65],
            release: [0; 65],
            version: [0; 65],
            machine: [0; 65],
            domainname: [0; 65],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn syscall_numbers_match_linux_x86_64_contract() {
        assert_eq!(Syscall::Read as u64, 0);
        assert_eq!(Syscall::Write as u64, 1);
        assert_eq!(Syscall::Mmap as u64, 9);
        assert_eq!(Syscall::Clone as u64, 56);
        assert_eq!(Syscall::Execve as u64, 59);
        assert_eq!(Syscall::Exit as u64, 60);
        assert_eq!(Syscall::Futex as u64, 202);
        assert_eq!(Syscall::Openat as u64, 257);
        assert_eq!(Syscall::Getrandom as u64, 318);
        assert_eq!(Syscall::Statx as u64, 332);
    }
    #[test]
    fn linux_error_range_is_exact() {
        assert!(is_error_return(-1));
        assert!(is_error_return(-4095));
        assert!(!is_error_return(-4096));
        assert!(!is_error_return(0));
    }
    #[test]
    fn syscall_argument_layout_is_seven_words() {
        assert_eq!(core::mem::size_of::<SyscallArgs>(), 56);
        assert_eq!(core::mem::size_of::<Timespec>(), 16);
    }

    #[test]
    fn linux_l2_memory_and_tls_constants_match_x86_64_abi() {
        assert_eq!(LINUX_PROT_READ, 1);
        assert_eq!(LINUX_PROT_WRITE, 2);
        assert_eq!(LINUX_PROT_EXEC, 4);
        assert_eq!(LINUX_MAP_PRIVATE | LINUX_MAP_ANONYMOUS, 0x22);
        assert_eq!(LINUX_ARCH_SET_FS, 0x1002);
        assert_eq!(LINUX_ARCH_GET_FS, 0x1003);
    }
}
