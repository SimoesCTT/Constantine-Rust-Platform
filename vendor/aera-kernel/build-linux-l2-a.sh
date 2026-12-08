#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

BASE_ISO="$ROOT/aera-nmi-r7.iso"
OUTPUT_ISO="$ROOT/aera-linux-l2-a.iso"
KERNEL="$ROOT/target/x86_64-unknown-none/release/aera-kernel"
LOG_DIR="$ROOT/linux-l2-a-logs"
mkdir -p "$LOG_DIR"

for tool in cargo rustup xorriso qemu-system-x86_64; do
  command -v "$tool" >/dev/null 2>&1 || {
    echo "ERROR: required tool '$tool' is missing. See LINUX-L2-A-BUILD.md for Fedora packages." >&2
    exit 2
  }
done

if [[ ! -f "$BASE_ISO" ]]; then
  echo "ERROR: baseline UEFI ISO missing: $BASE_ISO" >&2
  exit 2
fi

if ! rustup target list --installed | grep -qx 'x86_64-unknown-none'; then
  rustup target add x86_64-unknown-none
fi

# Normalize Rust formatting first, then verify it. This makes the build script
# resilient to rustfmt-version differences in the packaged source snapshot.
echo '[1/4] Formatting and workspace tests'
if ! rustup component list --installed | grep -q '^rustfmt-'; then
  rustup component add rustfmt
fi
cargo fmt --all
cargo fmt --all -- --check
cargo test --workspace

echo '[2/4] Building AERA kernel for bare-metal x86_64'
cargo build --release -p aera-kernel --target x86_64-unknown-none
[[ -s "$KERNEL" ]] || { echo "ERROR: kernel artifact not produced: $KERNEL" >&2; exit 3; }

# Reuse the accepted Limine UEFI boot image and replace only its kernel payload.
echo '[3/4] Rebuilding UEFI ISO with the newly compiled AERA kernel'
rm -f "$OUTPUT_ISO"
xorriso -indev "$BASE_ISO" -outdev "$OUTPUT_ISO" \
  -map "$KERNEL" /boot/aera-kernel \
  -boot_image any replay -commit -end
[[ -s "$OUTPUT_ISO" ]] || { echo 'ERROR: xorriso did not create the output ISO' >&2; exit 4; }

OVMF_CODE=""
for candidate in \
  /usr/share/edk2/ovmf/OVMF_CODE.fd \
  /usr/share/edk2/ovmf/OVMF_CODE.secboot.fd \
  /usr/share/OVMF/OVMF_CODE.fd; do
  if [[ -f "$candidate" ]]; then OVMF_CODE="$candidate"; break; fi
done
if [[ -z "$OVMF_CODE" ]]; then
  echo 'ERROR: OVMF_CODE.fd not found. Install edk2-ovmf.' >&2
  exit 2
fi

VARS="$ROOT/OVMF_VARS_LINUX_L2_A.fd"
cp "$ROOT/OVMF_VARS_R7.fd" "$VARS"
SERIAL="$LOG_DIR/serial.log"
DEBUG="$LOG_DIR/debugcon.log"
rm -f "$SERIAL" "$DEBUG"

echo '[4/4] Booting the rebuilt ISO in four-vCPU QEMU (90-second acceptance window)'
set +e
timeout --signal=INT --kill-after=5s 90s qemu-system-x86_64 \
  -machine q35 -cpu max -smp 4 -m 4G \
  -device virtio-gpu-pci \
  -drive "if=pflash,format=raw,readonly=on,file=$OVMF_CODE" \
  -drive "if=pflash,format=raw,file=$VARS" \
  -cdrom "$OUTPUT_ISO" -boot d \
  -serial "file:$SERIAL" \
  -debugcon "file:$DEBUG" \
  -global isa-debugcon.iobase=0xe9 -no-reboot
QEMU_STATUS=$?
set -e
# timeout/INT is expected: the OS remains running after the finite smoke test.
if [[ $QEMU_STATUS -ne 0 && $QEMU_STATUS -ne 124 && $QEMU_STATUS -ne 130 && $QEMU_STATUS -ne 143 ]]; then
  echo "ERROR: QEMU exited unexpectedly with status $QEMU_STATUS" >&2
  exit "$QEMU_STATUS"
fi

if ! grep -Fq 'AERA Linux ABI L2-A: mmap/munmap/mprotect/brk/TLS PASS' "$SERIAL"; then
  echo 'FAIL: Linux ABI L2-A user program did not complete mmap/munmap/mprotect/brk/TLS/getpid/write/exit.' >&2
  echo "Inspect: $SERIAL and $DEBUG" >&2
  exit 5
fi
if ! grep -Fq '[LINUX-ABI] PASS: PID' "$SERIAL"; then
  echo 'FAIL: kernel did not report managed Linux exit.' >&2
  echo "Inspect: $SERIAL and $DEBUG" >&2
  exit 6
fi

echo
echo 'AERA Linux ABI L2-A ACCEPTED in QEMU.'
echo "ISO:    $OUTPUT_ISO"
echo "Serial: $SERIAL"
echo "Debug:  $DEBUG"
echo 'Scope: static x86-64 ELF + Linux SYSCALL getpid/write/exit + anonymous private mmap/munmap + mprotect + brk + ARCH_SET_FS/ARCH_GET_FS.'
echo 'execve, file-backed/shared mmap, clone/futex, dynamic ELF and general Linux compatibility remain unimplemented.'
