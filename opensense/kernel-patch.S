.text

.globl o_rdmsr32
o_rdmsr32:
    movl %edi, %ecx
    rdmsr
    shlq $32, %rdx
    orq %rdx, %rax
    retq

.globl o_priv_enter
o_priv_enter:
    pushfq
    popq %r9                       // rflags before cli
    cli
    movq %cr0, %r8                 // cr0 before the WP clear
    movq %r8, %r10
    andq $0xFFFFFFFFFFFEFFFF, %r10 // clear WP, bit 16
    movq %r10, %cr0
    movq %r8, %rax                 // return .cr0
    movq %r9, %rdx                 // return .flags
    retq

.globl o_priv_exit
o_priv_exit:
    movq %rdi, %cr0                // cr0 first, then rflags
    pushq %rsi
    popfq
    retq

.globl o_serialize
o_serialize:
    pushq %rbx                     // cpuid clobbers rbx
    xorl %eax, %eax
    cpuid
    popq %rbx
    retq
