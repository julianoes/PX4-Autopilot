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
#pragma once

#include "../../../stm32_common/include/px4_arch/micro_hal.h"

__BEGIN_DECLS

#define PX4_SOC_ARCH_ID             PX4_SOC_ARCH_ID_STM32N6

#include <chip.h>
#include <arm_internal.h> // up_systemreset()
#include <hardware/stm32_rcc.h>
#include <hardware/stm32_tamp.h>

#define PX4_NUMBER_I2C_BUSES        STM32_NI2C

/* Names used by the code shared with the other STM32 families */

#define GPIO_SPEED_2MHz             GPIO_SPEED_2MHZ
#define GPIO_SPEED_50MHz            GPIO_SPEED_50MHZ

#define STM32_RCC_APB1ENR           STM32_RCC_APB1LENR
#define RCC_APB1ENR_TIM2EN          RCC_APB1LENR_TIM2EN
#define RCC_APB1ENR_TIM3EN          RCC_APB1LENR_TIM3EN
#define RCC_APB1ENR_TIM4EN          RCC_APB1LENR_TIM4EN
#define RCC_APB1ENR_TIM5EN          RCC_APB1LENR_TIM5EN

/* The backup registers are part of the TAMP */

#define STM32_RTC_BK0R              STM32_TAMP_BKPR(0)

__END_DECLS
