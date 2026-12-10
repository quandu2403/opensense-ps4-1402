.text

.globl _start
_start:
    pushq %rbp
    movq %rsp, %rbp
    andq $-16, %rsp
    xorl %edi, %edi                // argc = 0
    xorl %esi, %esi                // argv = NULL
    callq main
    movq %rbp, %rsp                // GoldHEN runs _start on a ScePartyDaemon worker thread;
    popq %rbp                      // return cleanly instead of SYS_exit (1) which kills host
    retq

.globl os_syscall
os_syscall:
    movq %rdi, %rax                // number
    movq %rsi, %rdi                // arg1
    movq %rdx, %rsi                // arg2
    movq %rcx, %rdx                // arg3
    movq %r8, %r10                 // arg4, kernel ABI wants r10
    movq %r9, %r8                  // arg5
    movq 8(%rsp), %r9              // arg6, pushed by the C caller
    syscall
    jnc .Lsc_done
    negq %rax                      // flip errno negative
.Lsc_done:
    retq
