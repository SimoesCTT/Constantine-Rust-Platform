.intel_syntax noprefix
.section .text
.global _start
_start:
    mov eax, 39
    syscall
    test rax, rax
    jz fail

    mov eax, 9
    xor edi, edi
    mov esi, 4096
    mov edx, 3
    mov r10d, 0x22
    mov r8, -1
    xor r9d, r9d
    syscall
    test rax, rax
    js fail
    mov r12, rax

    // ARCH_SET_FS and ARCH_GET_FS use the anonymous mapping as the TLS slot.
    mov eax, 158
    mov edi, 0x1002
    mov rsi, r12
    syscall
    test rax, rax
    jne fail
    mov eax, 158
    mov edi, 0x1003
    mov rsi, r12
    syscall
    test rax, rax
    jne fail
    cmp qword ptr [r12], r12
    jne fail
    mov eax, 158
    mov edi, 0x1002
    xor esi, esi
    syscall
    test rax, rax
    jne fail

    // Exercise PROT_NONE -> read-only -> read/write transitions.
    mov eax, 10
    mov rdi, r12
    mov esi, 4096
    xor edx, edx
    syscall
    test rax, rax
    jne fail
    mov eax, 10
    mov rdi, r12
    mov esi, 4096
    mov edx, 1
    syscall
    test rax, rax
    jne fail
    mov eax, 10
    mov rdi, r12
    mov esi, 4096
    mov edx, 3
    syscall
    test rax, rax
    jne fail
    mov byte ptr [r12], 0x5a
    mov rdi, r12
    mov esi, 4096
    mov eax, 11
    syscall
    test rax, rax
    jne fail

    mov eax, 12
    xor edi, edi
    syscall
    mov rbx, rax
    lea rdi, [rbx + 4096]
    mov eax, 12
    syscall
    cmp rax, rdi
    jne fail
    mov byte ptr [rbx], 0x33
    mov rdi, rbx
    mov eax, 12
    syscall
    cmp rax, rbx
    jne fail

    mov eax, 1
    mov edi, 1
    lea rsi, [rip + success_message]
    mov edx, success_message_end - success_message
    syscall
    mov eax, 60
    xor edi, edi
    syscall
fail:
    mov eax, 60
    mov edi, 1
    syscall
    jmp .
.org 0x180
success_message:
    .ascii "AERA Linux ABI L2-A: mmap/munmap/mprotect/brk/TLS PASS\n"
success_message_end:
