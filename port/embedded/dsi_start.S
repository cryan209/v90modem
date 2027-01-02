.syntax unified
.cpu arm946e-s
.arm
.global _start
.section .text.boot,"ax",%progbits
_start:
    msr cpsr_c,#0xdf
    ldr sp,=0x02fd0000
    mrc p15,0,r0,c1,c0,0
    bic r0,r0,#4
    mcr p15,0,r0,c1,c0,0
    mov r0,#0
    mcr p15,0,r0,c7,c10,4
    ldr r1,=__bss_start
    ldr r2,=__bss_end
1:  cmp r1,r2
    strlo r0,[r1],#4
    blo 1b
    bl dsi_main
2:  b 2b
.section .note.GNU-stack,"",%progbits
