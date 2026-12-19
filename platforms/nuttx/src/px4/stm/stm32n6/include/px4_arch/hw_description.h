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

#include "../../../stm32_common/include/px4_arch/hw_description.h"

/*
 * The DMA maps are the requests for the DMA channel, they are the same for DMA1 (GPDMA1) and
 * DMA2 (HPDMA1)
 */

static inline constexpr uint32_t getTimerUpdateDMAMap(Timer::Timer timer, const DMA &dma)
{
	switch (timer) {
	case Timer::Timer1: return GPDMA_REQ_TIM1_UP;

	case Timer::Timer2: return GPDMA_REQ_TIM2_UP;

	case Timer::Timer3: return GPDMA_REQ_TIM3_UP;

	case Timer::Timer4: return GPDMA_REQ_TIM4_UP;

	case Timer::Timer5: return GPDMA_REQ_TIM5_UP;

	case Timer::Timer8: return GPDMA_REQ_TIM8_UP;

	case Timer::Timer15: return GPDMA_REQ_TIM15_UP;

	case Timer::Timer16: return GPDMA_REQ_TIM16_UP;

	case Timer::Timer17: return GPDMA_REQ_TIM17_UP;

	default: break;
	}

	constexpr_assert(false, "Timer has no DMA update request");
	return 0;
}

static inline constexpr void getTimerChannelDMAMap(Timer::Timer timer, const DMA &dma, uint32_t *dma_map_ch)
{
	switch (timer) {
	case Timer::Timer1:
		dma_map_ch[0] = GPDMA_REQ_TIM1_CH1;
		dma_map_ch[1] = GPDMA_REQ_TIM1_CH2;
		dma_map_ch[2] = GPDMA_REQ_TIM1_CH3;
		dma_map_ch[3] = GPDMA_REQ_TIM1_CH4;
		break;

	case Timer::Timer2:
		dma_map_ch[0] = GPDMA_REQ_TIM2_CH1;
		dma_map_ch[1] = GPDMA_REQ_TIM2_CH2;
		dma_map_ch[2] = GPDMA_REQ_TIM2_CH3;
		dma_map_ch[3] = GPDMA_REQ_TIM2_CH4;
		break;

	case Timer::Timer3:
		dma_map_ch[0] = GPDMA_REQ_TIM3_CH1;
		dma_map_ch[1] = GPDMA_REQ_TIM3_CH2;
		dma_map_ch[2] = GPDMA_REQ_TIM3_CH3;
		dma_map_ch[3] = GPDMA_REQ_TIM3_CH4;
		break;

	case Timer::Timer4:
		dma_map_ch[0] = GPDMA_REQ_TIM4_CH1;
		dma_map_ch[1] = GPDMA_REQ_TIM4_CH2;
		dma_map_ch[2] = GPDMA_REQ_TIM4_CH3;
		dma_map_ch[3] = GPDMA_REQ_TIM4_CH4;
		break;

	case Timer::Timer5:
		dma_map_ch[0] = GPDMA_REQ_TIM5_CH1;
		dma_map_ch[1] = GPDMA_REQ_TIM5_CH2;
		dma_map_ch[2] = GPDMA_REQ_TIM5_CH3;
		dma_map_ch[3] = GPDMA_REQ_TIM5_CH4;
		break;

	case Timer::Timer8:
		dma_map_ch[0] = GPDMA_REQ_TIM8_CH1;
		dma_map_ch[1] = GPDMA_REQ_TIM8_CH2;
		dma_map_ch[2] = GPDMA_REQ_TIM8_CH3;
		dma_map_ch[3] = GPDMA_REQ_TIM8_CH4;
		break;

	case Timer::Timer15:
		dma_map_ch[0] = GPDMA_REQ_TIM15_CH1;
		dma_map_ch[1] = GPDMA_REQ_TIM15_CH2;
		break;

	case Timer::Timer16:
		dma_map_ch[0] = GPDMA_REQ_TIM16_CH1;
		break;

	case Timer::Timer17:
		dma_map_ch[0] = GPDMA_REQ_TIM17_CH1;
		break;

	default: break;
	}
}
