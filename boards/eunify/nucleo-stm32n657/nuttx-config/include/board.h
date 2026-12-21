/****************************************************************************
 * boards/eunify/nucleo-stm32n657/nuttx-config/include/board.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#ifndef __BOARDS_EUNIFY_NUCLEO_STM32N657_INCLUDE_BOARD_H
#define __BOARDS_EUNIFY_NUCLEO_STM32N657_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#ifndef __ASSEMBLY__
#  include <stdint.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Clocking *****************************************************************/

/* Single PLL1 fed from the 48 MHz HSE crystal.  See
 * arch/arm/src/stm32n6/stm32n6xx_rcc.c for the board.h clock macros.
 */

#define STM32_HSI_FREQUENCY     64000000ul
#define STM32_LSI_FREQUENCY     32000
#define STM32_LSE_FREQUENCY     32768

/* HSE 48 MHz
 *   PLL1 = HSE / 3 * 50 = 800 MHz
 *     IC1  /2  = 400 MHz  -> CPU clock (CPUSW)
 *     IC2  /2  = 400 MHz  \
 *     IC6  /3  = 267 MHz   > SYSCLK components (SYSSW IC2_IC6_IC11)
 *     IC11 /2  = 400 MHz  /
 *   HPRE /2   = 200 MHz  -> HCLK
 *   PPREx /1  = 200 MHz  -> PCLK1/2/4/5
 *   TIMPRE /2 = 200 MHz  -> timer kernel clock
 *
 * The GPDMA runs on HCLK. With a slow one it can not keep up with DShot600
 * on 4 channels next to SPI transfers.
 *
 * Works with VOS low, no VDDCORE overdrive required.
 */

#define STM32_BOARD_USEHSE
#define STM32_HSE_FREQUENCY     48000000ul
#define STM32_HSE_DIV2          /* hse_div2_osc_ck = HSE / 2 (USB PHY) */

#define STM32_PLL1_SRC          RCC_PLL1CFGR1_SEL_HSE
#define STM32_PLL1_M            3
#define STM32_PLL1_N            50
#define STM32_PLL1_FREQUENCY    800000000ul

#define STM32_IC1_SRC           RCC_ICCFGR_SEL_PLL1
#define STM32_IC1_DIV           2
#define STM32_IC2_SRC           RCC_ICCFGR_SEL_PLL1
#define STM32_IC2_DIV           2
#define STM32_IC6_SRC           RCC_ICCFGR_SEL_PLL1
#define STM32_IC6_DIV           3
#define STM32_IC11_SRC          RCC_ICCFGR_SEL_PLL1
#define STM32_IC11_DIV          2

#define STM32_CPUCLK_FREQUENCY  (STM32_PLL1_FREQUENCY / STM32_IC1_DIV)
#define STM32_SYSCLK_FREQUENCY  (STM32_PLL1_FREQUENCY / STM32_IC2_DIV)
#define STM32_RCC_CFGR2_HPRE    RCC_CFGR2_HPRE_SYSCLKd2
#define STM32_RCC_CFGR2_TIMPRE  RCC_CFGR2_TIMPRE_SYSCLKd2
#define STM32_HCLK_FREQUENCY    (STM32_SYSCLK_FREQUENCY / 2)
#define STM32_TIMCLK_FREQUENCY  (STM32_SYSCLK_FREQUENCY / 2)

#define STM32_PCLK1_FREQUENCY   STM32_HCLK_FREQUENCY
#define STM32_PCLK2_FREQUENCY   STM32_HCLK_FREQUENCY
#define STM32_PCLK4_FREQUENCY   STM32_HCLK_FREQUENCY
#define STM32_PCLK5_FREQUENCY   STM32_HCLK_FREQUENCY

/* Timer kernel clock (TIMG = SYSCLK / TIMPRE) */

#define STM32_APB1_TIM_FREQUENCY STM32_TIMCLK_FREQUENCY
#define STM32_APB2_TIM_FREQUENCY STM32_TIMCLK_FREQUENCY

#define STM32_TIM1_CLKIN         STM32_APB2_TIM_FREQUENCY
#define STM32_TIM8_CLKIN         STM32_APB2_TIM_FREQUENCY
#define STM32_TIM9_CLKIN         STM32_APB2_TIM_FREQUENCY
#define STM32_TIM15_CLKIN        STM32_APB2_TIM_FREQUENCY
#define STM32_TIM16_CLKIN        STM32_APB2_TIM_FREQUENCY
#define STM32_TIM17_CLKIN        STM32_APB2_TIM_FREQUENCY
#define STM32_TIM2_CLKIN         STM32_APB1_TIM_FREQUENCY
#define STM32_TIM3_CLKIN         STM32_APB1_TIM_FREQUENCY
#define STM32_TIM4_CLKIN         STM32_APB1_TIM_FREQUENCY
#define STM32_TIM5_CLKIN         STM32_APB1_TIM_FREQUENCY
#define STM32_TIM6_CLKIN         STM32_APB1_TIM_FREQUENCY
#define STM32_TIM7_CLKIN         STM32_APB1_TIM_FREQUENCY
#define STM32_TIM10_CLKIN        STM32_APB1_TIM_FREQUENCY
#define STM32_TIM11_CLKIN        STM32_APB1_TIM_FREQUENCY
#define STM32_TIM12_CLKIN        STM32_APB1_TIM_FREQUENCY
#define STM32_TIM13_CLKIN        STM32_APB1_TIM_FREQUENCY
#define STM32_TIM14_CLKIN        STM32_APB1_TIM_FREQUENCY

/* LPTIM kernel clocks (RCC_CCIPR12 LPTIMxSEL reset values): LPTIM1 on
 * PCLK1, LPTIM2-5 on PCLK4 (= HCLK, PPRE4 /1)
 */

#define STM32_LPTIM1_CLKIN       STM32_PCLK1_FREQUENCY
#define STM32_LPTIM2_CLKIN       STM32_HCLK_FREQUENCY
#define STM32_LPTIM3_CLKIN       STM32_HCLK_FREQUENCY
#define STM32_LPTIM4_CLKIN       STM32_HCLK_FREQUENCY
#define STM32_LPTIM5_CLKIN       STM32_HCLK_FREQUENCY

/* USART1 kernel clock: PCLK2, the HSI is not accurate enough for high baudrates */

#define STM32_RCC_CCIPR13_USART1SEL RCC_CCIPR13_USART1SEL_PCLK2
#define STM32_USART1_FREQUENCY      STM32_PCLK2_FREQUENCY

/* I/O voltage domains ******************************************************/

/* GPIO port E (USART1 TX/RX on PE5/PE6) is on the VddIO2 and VddIO3
 * domains; both are wired to the board's 1.8 V rail.  This mask is
 * applied to PWR_SVMCR3 early in boot to mark the supplies valid and
 * select their 1.8 V range.  VDDA18ADC is powered too, without ASV the
 * ADCs convert to 0.
 */

#define BOARD_PWR_VDDIO  (PWR_SVMCR3_VDDIO2SV    | PWR_SVMCR3_VDDIO3SV | \
                          PWR_SVMCR3_VDDIO2VRSEL | PWR_SVMCR3_VDDIO3VRSEL | \
                          PWR_SVMCR3_ASV)

/* The Arduino I2C pins (D15 PH9, D14 PC1) are on the VddIO4 domain */

#define BOARD_PWR_VDDIO4 PWR_SVMCR1_VDDIO4SV

/* Alternate function pin selections ****************************************/

/* USART1 GPIOs *************************************************************/

/* USART1 (Nucleo Virtual Console): PE5=TX (AF7), PE6=RX (AF7)
 * Connected to the on-board ST-Link to provide a Virtual COM Port.
 */

#define GPIO_USART1_TX   (GPIO_USART1_TX_3 | GPIO_SPEED_50MHZ)
#define GPIO_USART1_RX   (GPIO_USART1_RX_3 | GPIO_SPEED_50MHZ)

/* SPI5 on the Arduino connector */

#define GPIO_SPI5_SCK    (GPIO_SPI5_SCK_1 | GPIO_SPEED_50MHZ)  /* PE15 - D13 */
#define GPIO_SPI5_MISO   GPIO_SPI5_MISO_3                      /* PG1 - D12 */
#define GPIO_SPI5_MOSI   (GPIO_SPI5_MOSI_4 | GPIO_SPEED_50MHZ) /* PG2 - D11 */

/* SPI5 kernel clock: PCLK2 */

#define STM32_RCC_CCIPR9_SPI5SEL RCC_CCIPR9_SPI5SEL_PCLK2
#define STM32_SPI5_FREQUENCY     STM32_PCLK2_FREQUENCY

/* I2C GPIOs ****************************************************************/

/* I2C1: Arduino D15/D14 (PH9 SCL, PC1 SDA), kernel clock from the HSI
 * Slow edges: faster ones couple into the SPI5 clock on the same connector.
 */

#define GPIO_I2C1_SCL     (GPIO_I2C1_SCL_2 | GPIO_SPEED_2MHZ)
#define GPIO_I2C1_SDA     (GPIO_I2C1_SDA_1 | GPIO_SPEED_2MHZ)

#define STM32_RCC_CCIPR4_I2C1SEL RCC_CCIPR4_I2C1SEL_HSI
#define STM32_I2C1_FREQUENCY     STM32_HSI_FREQUENCY

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_board_initialize
 *
 * Description:
 *   All STM32N6 architectures must provide the following entry point.
 *   This entry point is called early in the initialization -- after all
 *   memory has been configured and mapped but before any devices
 *   have been initialized.
 *
 ****************************************************************************/

void stm32_board_initialize(void);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
/* XSPI2: Macronix MX25UM51245G, 512 Mbit octal NOR flash (boot flash, 1.8 V) */

#define GPIO_XSPI2_NCS   (GPIO_XSPI2_NCS_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_DQS   (GPIO_XSPI2_DQS_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_CLK   (GPIO_XSPI2_CLK_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO0   (GPIO_XSPI2_IO0_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO1   (GPIO_XSPI2_IO1_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO2   (GPIO_XSPI2_IO2_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO3   (GPIO_XSPI2_IO3_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO4   (GPIO_XSPI2_IO4_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO5   (GPIO_XSPI2_IO5_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO6   (GPIO_XSPI2_IO6_1 | GPIO_SPEED_100MHZ)
#define GPIO_XSPI2_IO7   (GPIO_XSPI2_IO7_1 | GPIO_SPEED_100MHZ)

#define STM32_RCC_CCIPR6_XSPI2SEL RCC_CCIPR6_XSPI2SEL_HCLK
#define STM32_XSPI2_FREQUENCY     STM32_HCLK_FREQUENCY

/* USB1 OTG HS on the user USB Type-C connector, the embedded PHY gets HSE / 2 */

#define STM32_RCC_CCIPR6_OTGPHY1SEL RCC_CCIPR6_OTGPHY1SEL_HSE_DIV_2_OSC
#define STM32_OTGPHY1_FREQUENCY     (STM32_HSE_FREQUENCY / 2)

#endif /* __BOARDS_EUNIFY_NUCLEO_STM32N657_INCLUDE_BOARD_H */
