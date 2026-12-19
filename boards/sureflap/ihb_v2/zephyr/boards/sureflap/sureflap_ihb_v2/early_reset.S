#include <zephyr/toolchain.h>

_ASM_FILE_PROLOGUE

GTEXT(soc_early_reset_hook)
GDATA(_vector_start)

/*
 * The ROM or MCUboot enters here with its own vector table active. Mask
 * interrupts, switch to our table and clear the NVIC, SysTick and pending
 * system exceptions. Ungate all clocks.
 * If WDOG1 was enabled before us (the enable bit cannot be
 * cleared), set the longest timeout and feed it once. Uses no stack.
 */
	.section .text.soc_early_reset_hook, "ax"
	.thumb_func
	.type soc_early_reset_hook, %function
soc_early_reset_hook:
	cpsid	i
	ldr	r0, =0x400b8000
	ldrh	r1, [r0]
	tst	r1, #4
	beq	2f
	orr	r1, r1, #0xff00
	strh	r1, [r0]
	ldr	r2, =0x5555
	strh	r2, [r0, #2]
	ldr	r2, =0xaaaa
	strh	r2, [r0, #2]
2:
	ldr	r0, =0x400fc068
	mvn	r1, #0
	movs	r2, #7
3:
	str	r1, [r0], #4
	subs	r2, #1
	bne	3b

	ldr	r0, =0xe000ed08
	ldr	r1, =_vector_start
	str	r1, [r0]
	dsb
	isb

	movs	r1, #0
	ldr	r0, =0xe000e010
	str	r1, [r0]

	mvns	r1, r1
	ldr	r0, =0xe000e180
	movs	r2, #5
1:
	str	r1, [r0]
	str	r1, [r0, #0x100]
	adds	r0, #4
	subs	r2, #1
	bne	1b

	ldr	r0, =0xe000ed04
	ldr	r1, =0x0a000000
	str	r1, [r0]
	dsb
	isb
	bx	lr
