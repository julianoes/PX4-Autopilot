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

/*
 * ADC driver for the STM32N6.
 *
 * NuttX has no ADC header for this chip, so the registers are defined here,
 * from RM0486 and ST's CMSIS device header. ADC1 and ADC2 share the kernel
 * clock and the common registers.
 */

#include <board_config.h>
#include <stdint.h>
#include <drivers/drv_adc.h>
#include <drivers/drv_hrt.h>
#include <px4_arch/adc.h>

#include <nuttx/arch.h>
#include <arm_internal.h>
#include <hardware/stm32_rcc.h>
#include <hardware/stm32n6xxx_rifsc.h>

#define REG(base, _reg) (*(volatile uint32_t *)((base) + (_reg)))

#define rISR(base)     REG((base), 0x00)
#define rCR(base)      REG((base), 0x08)
#define rCFGR1(base)   REG((base), 0x0c)
#define rCFGR2(base)   REG((base), 0x10)
#define rSMPR1(base)   REG((base), 0x14)
#define rSMPR2(base)   REG((base), 0x18)
#define rPCSEL(base)   REG((base), 0x1c)
#define rSQR1(base)    REG((base), 0x30)
#define rDR(base)      REG((base), 0x40)
#define rCALFACT(base) REG((base), 0xc4)

#define rCCR           REG(STM32_ADC12_COMMON_BASE, 0x08)

#define ADC_ISR_ADRDY        (1 << 0)
#define ADC_ISR_EOC          (1 << 2)

#define ADC_CR_ADEN          (1 << 0)
#define ADC_CR_ADSTART       (1 << 2)
#define ADC_CR_DEEPPWD       (1 << 29)
#define ADC_CR_ADCAL         (1u << 31)

#define ADC_CALFACT_S_MASK   (0x3ff)
#define ADC_CALFACT_CALADDOS (1u << 31)

#define ADC_CCR_VREFEN       (1 << 22)

#define ADC_SQR1_SQ1_SHIFT   (6)

/* Sample time of 46.5 cycles for all channels, 2.4 us per conversion at 25 MHz */
#define ADC_SMP_46P5         (5)
#define ADC_SMPR_DEFAULT     ((ADC_SMP_46P5 << 0) | (ADC_SMP_46P5 << 3) | (ADC_SMP_46P5 << 6) | \
			      (ADC_SMP_46P5 << 9) | (ADC_SMP_46P5 << 12) | (ADC_SMP_46P5 << 15) | \
			      (ADC_SMP_46P5 << 18) | (ADC_SMP_46P5 << 21) | (ADC_SMP_46P5 << 24) | \
			      (ADC_SMP_46P5 << 27))

/* The ADC kernel clock is HCLK divided by ADCPRE + 1. The datasheet gives
 * 5 Msps at 12 bit, 25 MHz stays well below the limit. */
#define ADC_KERNEL_DIVIDER   (STM32_HCLK_FREQUENCY / 25000000)

#define ADC_CALIBRATION_STEPS 8

#define RIFSC_PERIPH_ADC12   (2 * 32 + 0)

static bool adc_wait(uint32_t base_address, uint32_t flag, hrt_abstime timeout_us)
{
	const hrt_abstime start = hrt_absolute_time();

	while ((rISR(base_address) & flag) == 0) {
		if (hrt_elapsed_time(&start) > timeout_us) {
			return false;
		}
	}

	return true;
}

static int adc_enable(uint32_t base_address)
{
	/* ADEN can be ignored for a few ADC cycles after the calibration, keep
	 * setting it until the ADC is ready */
	const hrt_abstime start = hrt_absolute_time();

	while ((rISR(base_address) & ADC_ISR_ADRDY) == 0) {
		if ((rCR(base_address) & ADC_CR_ADEN) == 0) {
			rCR(base_address) = ADC_CR_ADEN;
		}

		if (hrt_elapsed_time(&start) > 500) {
			return -1;
		}
	}

	return OK;
}

/* Run a single conversion of the current sequence, return UINT32_MAX on timeout.
 * cr holds the CR bits to keep, writing 0 clears ADCAL. */
static uint32_t adc_convert(uint32_t base_address, uint32_t cr = 0)
{
	rISR(base_address) = ADC_ISR_EOC;
	rCR(base_address) = cr | ADC_CR_ADSTART;

	if (!adc_wait(base_address, ADC_ISR_EOC, 50)) {
		return UINT32_MAX;
	}

	return rDR(base_address);
}

/* The offset calibration of the N6 is done in software: with ADCAL set, the
 * conversions measure the offset, and their average is the calibration
 * factor. If the offset is not positive, the additional offset is enabled
 * and the measurement repeated. */
static int adc_calibrate(uint32_t base_address)
{
	rCALFACT(base_address) = 0;
	rCR(base_address) = ADC_CR_ADCAL;

	for (int attempt = 0; attempt < 2; attempt++) {
		uint32_t sum = 0;

		for (int i = 0; i < ADC_CALIBRATION_STEPS; i++) {
			const uint32_t value = adc_convert(base_address, ADC_CR_ADCAL);

			if (value == UINT32_MAX) {
				rCR(base_address) = 0;
				return -1;
			}

			sum += value;
		}

		const uint32_t factor = sum / ADC_CALIBRATION_STEPS;

		if (factor > 0) {
			rCALFACT(base_address) = (rCALFACT(base_address) & ~ADC_CALFACT_S_MASK) | (factor & ADC_CALFACT_S_MASK);
			rCR(base_address) = 0;
			return OK;
		}

		rCALFACT(base_address) |= ADC_CALFACT_CALADDOS;
	}

	rCR(base_address) = 0;
	return -1;
}

int px4_arch_adc_init(uint32_t base_address)
{
	/* Perform ADC init once per ADC */

	static uint32_t once[SYSTEM_ADC_COUNT] {};
	static bool clock_enabled = false;

	uint32_t *free = nullptr;

	for (uint32_t i = 0; i < SYSTEM_ADC_COUNT; i++) {
		if (once[i] == base_address) {
			return OK;
		}

		if (free == nullptr && once[i] == 0) {
			free = &once[i];
		}
	}

	if (free == nullptr) {
		/* ADC misconfigured SYSTEM_ADC_COUNT too small */
		PANIC();
	}

	*free = base_address;

	if (!clock_enabled) {
		clock_enabled = true;

		/* The GPIOs are secure after reset, and a non-secure ADC can not
		 * connect to them: the pin channels would read a floating input. */
		modifyreg32(STM32_RIFSC_RISC_SECCFGR(RIFSC_PERIPH_REG(RIFSC_PERIPH_ADC12)), 0,
			    RIFSC_PERIPH_BIT(RIFSC_PERIPH_ADC12));
		modifyreg32(STM32_RIFSC_RISC_PRIVCFGR(RIFSC_PERIPH_REG(RIFSC_PERIPH_ADC12)), 0,
			    RIFSC_PERIPH_BIT(RIFSC_PERIPH_ADC12));

		/* Kernel clock from HCLK, divided */
		modifyreg32(STM32_RCC_CCIPR1, RCC_CCIPR1_ADC12SEL_MASK | RCC_CCIPR1_ADCPRE_MASK,
			    RCC_CCIPR1_ADC12SEL_HCLK | ((ADC_KERNEL_DIVIDER - 1) << RCC_CCIPR1_ADCPRE_SHIFT));

		/* Keep the clock running in WFI, otherwise a conversion stalls in idle */
		modifyreg32(STM32_RCC_AHB1LPENR, 0, RCC_AHB1LPENR_ADC12LPEN);
		modifyreg32(STM32_RCC_AHB1ENR, 0, RCC_AHB1ENR_ADC12EN);
		(void)getreg32(STM32_RCC_AHB1ENR);

		/* Internal voltage reference on ADC1 channel 17 */
		rCCR = ADC_CCR_VREFEN;
	}

	/* Leave deep power down, the regulator then needs 10 us to start */
	rCR(base_address) = 0;
	up_udelay(20);

	/* 12 bit, single conversion, software trigger, no oversampling */
	rCFGR1(base_address) = 0;
	rCFGR2(base_address) = 0;
	rSMPR1(base_address) = ADC_SMPR_DEFAULT;
	rSMPR2(base_address) = ADC_SMPR_DEFAULT;
	rSQR1(base_address) = 0;

	if (adc_enable(base_address) != OK) {
		return -1;
	}

	if (adc_calibrate(base_address) != OK) {
		return -2;
	}

	if (adc_enable(base_address) != OK) {
		return -3;
	}

	if (adc_convert(base_address) == UINT32_MAX) {
		return -4;
	}

	return OK;
}

void px4_arch_adc_uninit(uint32_t base_address)
{
	// nothing to do
}

uint32_t px4_arch_adc_sample(uint32_t base_address, unsigned channel)
{
	irqstate_t flags = px4_enter_critical_section();

	rPCSEL(base_address) |= 1 << channel;
	rSQR1(base_address) = channel << ADC_SQR1_SQ1_SHIFT;

	const uint32_t result = adc_convert(base_address);

	px4_leave_critical_section(flags);

	return result;
}

float px4_arch_adc_reference_v()
{
	return BOARD_ADC_POS_REF_V;
}

uint32_t px4_arch_adc_temp_sensor_mask()
{
	/* The temperature sensor of the N6 is not connected to the ADC */
	return 0;
}

uint32_t px4_arch_adc_dn_fullcount()
{
	return 1 << 12; // 12 bit ADC
}
