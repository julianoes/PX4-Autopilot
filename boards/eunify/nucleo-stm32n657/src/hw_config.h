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
 * @file hw_config.h
 *
 * Bootloader configuration
 */

#pragma once

/* Boot device selection list */
#define USB0_DEV                       0x01
#define SERIAL0_DEV                    0x02

/* The application runs from RAM, see nuttx-config/scripts/script.ld */
#define APP_LOAD_ADDRESS               0x34000400

/* The chip has no internal flash, everything is in the external flash:
 * 0x000000 bootloader, loaded by the boot ROM
 * 0x100000 application, loaded by the bootloader
 */
#define BOARD_HAS_EXTF                 1
#define BOARD_EXTF_APP                 1
#define EXTF_APP_OFFSET                0x100000
/* limited by the RAM between APP_LOAD_ADDRESS and the bootloader at 0x34180000 */
#define EXTF_SIZE                      0x17f000

#define BOOTLOADER_DELAY               5000
#define INTERFACE_USB                  1
#define INTERFACE_USB_CONFIG           "/dev/ttyACM0"
#define BOARD_USB_VBUS_SENSE_DISABLED  1
#define INTERFACE_USART                1
#define INTERFACE_USART_CONFIG         "/dev/ttyS0,115200"
#define BOARD_TYPE                     6570
#define BOARD_FLASH_SECTORS            0
#define BOARD_FLASH_SIZE               0

#define BOARD_PIN_LED_ACTIVITY         GPIO_nLED_BLUE
#define BOARD_PIN_LED_BOOTLOADER       GPIO_nLED_RED
#define BOARD_LED_ON                   0
#define BOARD_LED_OFF                  1

#define SERIAL_BREAK_DETECT_DISABLED   1

/* VBUS is not connected to a GPIO, so always wait for a host */
#define BOARD_BOOTLOADER_WAIT_FOR_HOST 1

#define ARCH_SN_MAX_LENGTH             12
#define APP_RESERVATION_SIZE           0
#define USB_DATA_ALIGN
#define BOOT_DEVICES_SELECTION         (USB0_DEV | SERIAL0_DEV)
#define BOOT_DEVICES_FILTER_ONUSB      (USB0_DEV | SERIAL0_DEV)
