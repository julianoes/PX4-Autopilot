/**
 * @file usb.c
 *
 * Board-specific USB functions.
 */

#include <px4_platform_common/px4_config.h>

#include <stdbool.h>

#include <nuttx/usb/usbdev.h>
#include <stm32_otg.h>

/* Required by the USB device driver, there is nothing to do on suspend */
__EXPORT void stm32_usbsuspend(struct usbdev_s *dev, bool resume)
{
}

/* VBUS is not connected to a GPIO, so always assume it, 0 means present */
__EXPORT int board_read_VBUS_state(void)
{
	return 0;
}
