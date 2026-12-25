.syntax unified
.cpu cortex-m0plus
.thumb
.section .bss.periph_stack,"aw",%nobits
.balign 8
.global __main_thread_stack_base__, __main_thread_stack_end__
__main_thread_stack_base__:
.space 6144
__main_thread_stack_end__:
.text
.global mspm0_enter_psp
.thumb_func
mspm0_enter_psp:
    ldr r2, =__main_thread_stack_end__
    msr psp, r2
    movs r2, #2
    msr control, r2
    isb
    ldr r2, =__StackTop
    msr msp, r2
    bx r1
