/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file board_config.h
 *
 * ST Nucleo-N657X0-Q internal definitions
 */

#pragma once

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>

#include <stm32_gpio.h>

/* LEDs are active low */

#define GPIO_nLED_RED   /* LD5 PG10 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTG|GPIO_PIN10)
#define GPIO_nLED_GREEN /* LD6 PG0  */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTG|GPIO_PIN0)
#define GPIO_nLED_BLUE  /* LD7 PG8  */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTG|GPIO_PIN8)

#define BOARD_OVERLOAD_LED     LED_RED

/* High-resolution timer */

#define HRT_TIMER              12
#define HRT_TIMER_CHANNEL      1

/* PWM: TIM1 CH1-4 on PE9 (D3), PE11 (D7), PE13 and PE14 (CN15 pins 28 and 26).
 * The TIM1 pins PA8-10 and PG15 can not be used, they are behind the ADC
 * amplifiers of A0, A1, A2 and A5. */

#define DIRECT_PWM_OUTPUT_CHANNELS 4
#define BOARD_NUM_IO_TIMERS        1

/* ADC: A0 (PA8) and A1 (PA9) on CN4 go through the amplifiers of the board,
 * which scale 3.3 V down to the 1.8 V range of the ADC. Channel 17 of ADC1
 * is the internal voltage reference. */

#define ADC1_CH(n)                  (n)

#define PX4_ADC_GPIO \
	/* PA8 */ (GPIO_ANALOG|GPIO_PORTA|GPIO_PIN8), \
	/* PA9 */ (GPIO_ANALOG|GPIO_PORTA|GPIO_PIN9)

#define ADC_A0_CHANNEL              /* PA8 */ ADC1_CH(5)
#define ADC_A1_CHANNEL              /* PA9 */ ADC1_CH(10)
#define ADC_VREFINT_CHANNEL                   ADC1_CH(17)

#define ADC_CHANNELS \
	((1 << ADC_A0_CHANNEL) | \
	 (1 << ADC_A1_CHANNEL) | \
	 (1 << ADC_VREFINT_CHANNEL))

#define BOARD_ADC_POS_REF_V         (1.8f)

#define BOARD_ENABLE_CONSOLE_BUFFER

__BEGIN_DECLS

#ifndef __ASSEMBLY__

/* Configure the SPI chip select GPIOs */
extern void stm32_spiinitialize(void);

extern void board_peripheral_reset(int ms);

#include <px4_platform_common/board_common.h>

#endif /* __ASSEMBLY__ */

__END_DECLS
