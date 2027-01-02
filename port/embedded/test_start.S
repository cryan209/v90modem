.syntax unified
.cpu arm946e-s
.arm
.global _start
.section .text.start,"ax",%progbits
_start:
    ldr r0,[sp]
    add r1,sp,#4
    bl main
    mov r7,#1
    svc #0
1:  b 1b
