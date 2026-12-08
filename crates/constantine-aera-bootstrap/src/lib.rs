#![no_std]
//! Deterministic AERA-native bootstrap orchestration for Constantine services.
//!
//! Each service is launched from a resident static ELF image. The bootstrapper
//! creates an owner endpoint, spawns the child, then delegates only the declared
//! READ/WRITE rights. Kernel capability attenuation remains authoritative.

pub const RIGHT_READ: u32 = 1;
pub const RIGHT_WRITE: u32 = 2;
pub const RIGHT_GRANT: u32 = 8;
pub const MAX_SERVICE_IMAGE_BYTES: usize = 1024 * 1024;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ServiceSpec<'a> {
    pub name: &'a str,
    pub elf_image: &'a [u8],
    /// Requested recipient rights; GRANT is rejected by bootstrap policy.
    pub delegated_rights: u32,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ServiceHandle {
    pub pid: u64,
    /// Owner-side endpoint capability, retained by bootstrap coordinator.
    pub endpoint: u64,
    /// Child-side delegated capability handle.
    pub child_endpoint: u64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BootstrapError {
    EmptyName,
    EmptyImage,
    ImageTooLarge,
    InvalidRights,
    Kernel(i64),
}

/// Narrow abstraction makes the bootstrap sequence host-testable without
/// executing AERA's interrupt ABI on a host machine.
pub trait BootstrapOps {
    fn create_endpoint(&mut self) -> Result<u64, i64>;
    fn spawn(&mut self, image: &[u8]) -> Result<u64, i64>;
    fn delegate(&mut self, endpoint: u64, pid: u64, rights: u32) -> Result<u64, i64>;
    fn close_endpoint(&mut self, endpoint: u64) -> Result<(), i64>;
}

/// Start one service using a fail-closed sequence. On spawn/delegation failure,
/// the owner endpoint is closed to prevent orphaned capability state. Since the
/// present AERA ABI has no terminate/reap syscall, a child already spawned but
/// not successfully delegated may remain alive; the returned error explicitly
/// does not imply process rollback.
pub fn start_service<O: BootstrapOps>(
    ops: &mut O,
    spec: ServiceSpec<'_>,
) -> Result<ServiceHandle, BootstrapError> {
    if spec.name.is_empty() {
        return Err(BootstrapError::EmptyName);
    }
    if spec.elf_image.is_empty() {
        return Err(BootstrapError::EmptyImage);
    }
    if spec.elf_image.len() > MAX_SERVICE_IMAGE_BYTES {
        return Err(BootstrapError::ImageTooLarge);
    }
    if spec.delegated_rights == 0 || spec.delegated_rights & !(RIGHT_READ | RIGHT_WRITE) != 0 {
        return Err(BootstrapError::InvalidRights);
    }

    let endpoint = ops.create_endpoint().map_err(BootstrapError::Kernel)?;
    let pid = match ops.spawn(spec.elf_image) {
        Ok(pid) if pid > 0 => pid,
        Ok(_) => {
            let _ = ops.close_endpoint(endpoint);
            return Err(BootstrapError::Kernel(-3));
        }
        Err(errno) => {
            let _ = ops.close_endpoint(endpoint);
            return Err(BootstrapError::Kernel(errno));
        }
    };
    match ops.delegate(endpoint, pid, spec.delegated_rights) {
        Ok(child_endpoint) if child_endpoint > 0 => Ok(ServiceHandle {
            pid,
            endpoint,
            child_endpoint,
        }),
        Ok(_) => {
            let _ = ops.close_endpoint(endpoint);
            Err(BootstrapError::Kernel(-3))
        }
        Err(errno) => {
            let _ = ops.close_endpoint(endpoint);
            Err(BootstrapError::Kernel(errno))
        }
    }
}

/// Concrete syscall-backed implementation. Only call inside AERA user mode.
pub struct NativeAeraBootstrap;
impl BootstrapOps for NativeAeraBootstrap {
    fn create_endpoint(&mut self) -> Result<u64, i64> {
        let result = unsafe { constantine_aera_syscall::create_ipc_endpoint() };
        if result < 0 {
            Err(result)
        } else {
            Ok(result as u64)
        }
    }
    fn spawn(&mut self, image: &[u8]) -> Result<u64, i64> {
        let result =
            unsafe { constantine_aera_syscall::spawn_process(image.as_ptr(), image.len()) };
        if result < 0 {
            Err(result)
        } else {
            Ok(result as u64)
        }
    }
    fn delegate(&mut self, endpoint: u64, pid: u64, rights: u32) -> Result<u64, i64> {
        let result =
            unsafe { constantine_aera_syscall::delegate_ipc_endpoint(endpoint, pid, rights) };
        if result < 0 {
            Err(result)
        } else {
            Ok(result as u64)
        }
    }
    fn close_endpoint(&mut self, endpoint: u64) -> Result<(), i64> {
        let result = unsafe { constantine_aera_syscall::close_ipc_endpoint(endpoint) };
        if result < 0 { Err(result) } else { Ok(()) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[derive(Default)]
    struct Mock {
        calls: [u8; 8],
        count: usize,
        fail: u8,
        close_fail: bool,
    }
    impl Mock {
        fn push(&mut self, n: u8) {
            self.calls[self.count] = n;
            self.count += 1;
        }
    }
    impl BootstrapOps for Mock {
        fn create_endpoint(&mut self) -> Result<u64, i64> {
            self.push(1);
            if self.fail == 1 { Err(-5) } else { Ok(41) }
        }
        fn spawn(&mut self, _: &[u8]) -> Result<u64, i64> {
            self.push(2);
            if self.fail == 2 {
                Err(-3)
            } else if self.fail == 4 {
                Ok(0)
            } else {
                Ok(77)
            }
        }
        fn delegate(&mut self, _: u64, _: u64, _: u32) -> Result<u64, i64> {
            self.push(3);
            if self.fail == 3 {
                Err(-1)
            } else if self.fail == 5 {
                Ok(0)
            } else {
                Ok(88)
            }
        }
        fn close_endpoint(&mut self, _: u64) -> Result<(), i64> {
            self.push(4);
            if self.close_fail { Err(-9) } else { Ok(()) }
        }
    }
    #[test]
    fn happy_path_orders_create_spawn_delegate() {
        let mut mock = Mock::default();
        let result = start_service(
            &mut mock,
            ServiceSpec {
                name: "nav",
                elf_image: &[1],
                delegated_rights: RIGHT_READ | RIGHT_WRITE,
            },
        )
        .unwrap();
        assert_eq!(
            result,
            ServiceHandle {
                pid: 77,
                endpoint: 41,
                child_endpoint: 88
            }
        );
        assert_eq!(&mock.calls[..3], &[1, 2, 3]);
    }
    #[test]
    fn spawn_failure_closes_owner_endpoint() {
        let mut mock = Mock {
            fail: 2,
            ..Mock::default()
        };
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[1],
                    delegated_rights: RIGHT_READ
                }
            ),
            Err(BootstrapError::Kernel(-3))
        );
        assert_eq!(&mock.calls[..3], &[1, 2, 4]);
    }
    #[test]
    fn delegation_failure_closes_endpoint() {
        let mut mock = Mock {
            fail: 3,
            ..Mock::default()
        };
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[1],
                    delegated_rights: RIGHT_WRITE
                }
            ),
            Err(BootstrapError::Kernel(-1))
        );
        assert_eq!(&mock.calls[..4], &[1, 2, 3, 4]);
    }
    #[test]
    fn rejects_grant_right_at_policy_layer() {
        let mut mock = Mock::default();
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[1],
                    delegated_rights: RIGHT_READ | RIGHT_GRANT
                }
            ),
            Err(BootstrapError::InvalidRights)
        );
        assert_eq!(mock.count, 0);
    }
    #[test]
    fn endpoint_creation_failure_stops_before_spawn() {
        let mut mock = Mock {
            fail: 1,
            ..Mock::default()
        };
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[1],
                    delegated_rights: RIGHT_READ
                }
            ),
            Err(BootstrapError::Kernel(-5))
        );
        assert_eq!(&mock.calls[..1], &[1]);
    }
    #[test]
    fn zero_spawn_pid_closes_owner_endpoint() {
        let mut mock = Mock {
            fail: 4,
            ..Mock::default()
        };
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[1],
                    delegated_rights: RIGHT_READ
                }
            ),
            Err(BootstrapError::Kernel(-3))
        );
        assert_eq!(&mock.calls[..3], &[1, 2, 4]);
    }
    #[test]
    fn zero_delegated_endpoint_closes_owner_endpoint() {
        let mut mock = Mock {
            fail: 5,
            ..Mock::default()
        };
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[1],
                    delegated_rights: RIGHT_READ
                }
            ),
            Err(BootstrapError::Kernel(-3))
        );
        assert_eq!(&mock.calls[..4], &[1, 2, 3, 4]);
    }
    #[test]
    fn cleanup_failure_does_not_replace_primary_spawn_error() {
        let mut mock = Mock {
            fail: 2,
            close_fail: true,
            ..Mock::default()
        };
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[1],
                    delegated_rights: RIGHT_READ
                }
            ),
            Err(BootstrapError::Kernel(-3))
        );
        assert_eq!(&mock.calls[..3], &[1, 2, 4]);
    }
    #[test]
    fn validates_empty_and_oversized_images_before_syscalls() {
        let mut mock = Mock::default();
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &[],
                    delegated_rights: RIGHT_READ
                }
            ),
            Err(BootstrapError::EmptyImage)
        );
        let large = [0u8; MAX_SERVICE_IMAGE_BYTES + 1];
        assert_eq!(
            start_service(
                &mut mock,
                ServiceSpec {
                    name: "nav",
                    elf_image: &large,
                    delegated_rights: RIGHT_READ
                }
            ),
            Err(BootstrapError::ImageTooLarge)
        );
        assert_eq!(mock.count, 0);
    }
}
