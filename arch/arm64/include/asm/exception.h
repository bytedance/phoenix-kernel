/*
 * Based on arch/arm/include/asm/exception.h
 *
 * Copyright (C) 2012 ARM Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * This file was modified by Pico Immersive Pte. Ltd ("Pico"). and/or its
 * affiliates on 2022/10/15
 */
#ifndef __ASM_EXCEPTION_H
#define __ASM_EXCEPTION_H

#include <asm/esr.h>

#include <linux/interrupt.h>

#define __exception	__attribute__((section(".exception.text")))
#ifdef CONFIG_FUNCTION_GRAPH_TRACER
#define __exception_irq_entry	__irq_entry
#else
#define __exception_irq_entry	__exception
#endif

static inline u32 disr_to_esr(u64 disr)
{
	unsigned int esr = ESR_ELx_EC_SERROR << ESR_ELx_EC_SHIFT;

	if ((disr & DISR_EL1_IDS) == 0)
		esr |= (disr & DISR_EL1_ESR_MASK);
	else
		esr |= (disr & ESR_ELx_ISS_MASK);

	return esr;
}

bool suitable_to_call_on_irq_stack(unsigned long sp);
/* this function is only safe to be called with preemption disabled +
 * irq disabled + non irq context */
asmlinkage void call_on_irq_stack(void *parm, void *func);
#define CALL_ON_IRQ_STACK0(func)					\
	do {								\
		char sp;						\
		if (suitable_to_call_on_irq_stack((unsigned long)(&sp))) \
			call_on_irq_stack((void *)(NULL), (void *)(func)); \
		else							\
			func();						\
	} while (0)

#define CALL_ON_IRQ_STACK1(p1, func)					\
	do {								\
		char sp;						\
		if (suitable_to_call_on_irq_stack((unsigned long)(&sp))) \
			call_on_irq_stack((void *)(p1), (void *)(func)); \
		else							\
			func(p1);					\
	} while (0)


#endif	/* __ASM_EXCEPTION_H */
