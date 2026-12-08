.intel_syntax noprefix
.section .text
.global _start
_start:
    # A missing executable must fail without damaging the current image.
    mov eax, 59
    lea rdi, [rip + missing_path]
    xor esi, esi
    xor edx, edx
    syscall
    cmp rax, -2                 # ENOENT
    jne fail

    # Replace this process image. Success must not return to this code.
    mov eax, 59
    lea rdi, [rip + child_path]
    xor esi, esi
    xor edx, edx
    syscall

fail:
    mov eax, 60
    mov edi, 2
    syscall
    jmp .

missing_path: .asciz "/bin/no-such-aera-test"
child_path:   .asciz "/bin/aera-l2b-child"
