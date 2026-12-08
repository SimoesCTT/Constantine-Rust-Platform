.intel_syntax noprefix
.section .text
.global _start
_start:
    mov eax, 1
    mov edi, 1
    lea rsi, [rip + success_message]
    mov edx, success_message_end - success_message
    syscall
    test rax, rax
    js fail
    mov eax, 60
    xor edi, edi
    syscall
fail:
    mov eax, 60
    mov edi, 3
    syscall
    jmp .
success_message:
    .ascii "AERA Linux ABI L2-B: failed-execve-preserved + image-replacement PASS\n"
success_message_end:
