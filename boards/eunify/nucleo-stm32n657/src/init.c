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
 * @file init.c
 *
 * Board specific early startup code
 */

#include <px4_platform_common/px4_config.h>

#include <syslog.h>

#include <nuttx/board.h>

#include "board_config.h"

#include <drivers/drv_board_led.h>
#include <parameters/param.h>
#include <px4_platform_common/init.h>
#include <px4_arch/io_timer.h>

__BEGIN_DECLS
extern void led_init(void);
extern void led_on(int led);
extern void led_off(int led);
extern int cdcacm_autostart_main(int argc, char *argv[]);
extern int mavlink_main(int argc, char *argv[]);
__END_DECLS

/* No switchable peripheral power on this board */
__EXPORT void board_peripheral_reset(int ms)
{
}

/* Called before a reset (status >= 0), and on boot (status < 0) */
__EXPORT void board_on_reset(int status)
{
	for (int i = 0; i < DIRECT_PWM_OUTPUT_CHANNELS; ++i) {
		px4_arch_configgpio(io_timer_channel_get_gpio_output(i));
	}

	/* Hold the outputs low for long enough that the ESCs disarm, so that the
	 * reset cannot spin up the motors */
	if (status >= 0) {
		up_mdelay(100);
	}
}

/* Called early in the initialization, before any devices have been initialized */
__EXPORT void stm32_board_initialize(void)
{
	board_on_reset(-1);

	const uint32_t adc_gpios[] = { PX4_ADC_GPIO };

	for (unsigned i = 0; i < sizeof(adc_gpios) / sizeof(adc_gpios[0]); ++i) {
		px4_arch_configgpio(adc_gpios[i]);
	}

	led_init();
}

/* Called from the NuttX board initialization thread, before nsh is started */
__EXPORT void board_late_initialize(void)
{
	stm32_spiinitialize();

	if (px4_platform_init() != PX4_OK) {
		syslog(LOG_ERR, "[boot] platform init failed\n");
		led_on(LED_RED);
	}

	/* There is no startup script to do this from. Auto-detect the protocol: it
	 * also handles the reboot command for an upload, which MAVLink leaves to
	 * commander, and that is not part of this build. */
	const int32_t usb_auto_detect = 1;
	param_set_default_value(param_find("SYS_USB_AUTO"), &usb_auto_detect);

	char *cdcacm_argv[] = {"cdcacm_autostart", "start", NULL};
	cdcacm_autostart_main(2, cdcacm_argv);

	/* MAVLink holds back the parameters until it knows this */
	char *mavlink_argv[] = {"mavlink", "boot_complete", NULL};
	mavlink_main(2, mavlink_argv);

	drv_led_start();
	led_off(LED_BLUE);
	led_on(LED_GREEN);
}
