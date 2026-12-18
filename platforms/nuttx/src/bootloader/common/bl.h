/****************************************************************************
 *
 *   Copyright (c) 2012-2014 PX4 Development Team. All rights reserved.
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
 * @file bl.h
 *
 * Common bootloader definitions.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*****************************************************************************
 * Generic bootloader functions.
 */

/* enum for whether bootloading via USB or USART */
enum {
	NONE,
	USART,
	USB
};

/* board info forwarded from board-specific code to booloader */
struct boardinfo {
	uint32_t  board_type;
	uint32_t  board_rev;
	uint32_t  fw_size;
	uint32_t  systick_mhz;    /* systick input clock */
	uint32_t  extf_size;      /* usable external (QSPI) flash size in bytes, 0 if none */

} __attribute__((packed));

extern struct boardinfo board_info;

extern void jump_to_app(void);
extern void bootloader(unsigned timeout);
extern void delay(unsigned msec);

#ifdef BOOTLOADER_USE_TOC
/*
 * Override the buffer that jump_to_app() feeds to find_toc(). By default
 * the TOC is expected to sit at APP_LOAD_ADDRESS in a memory-mapped XIP
 * flash window (buffer = APP_LOAD_ADDRESS, length = BOARD_FLASH_SIZE).
 *
 * Boards that stage the TOC into a RAM scratch buffer (e.g. because the
 * PX4 image is loaded from mass storage) should call this once, before
 * jump_to_app() or the bootloader() protocol loop, to point find_toc()
 * at the staged copy. The pointer must remain valid until the jump.
 */
extern void bl_set_toc_buffer(const void *buf, size_t len);
#endif

#define BL_WAIT_MAGIC 0x19710317    /* magic number in PWR regs to wait in bootloader */

/* generic timers */
#define NTIMERS   4
#define TIMER_BL_WAIT 0
#define TIMER_CIN 1
#define TIMER_LED 2
#define TIMER_DELAY 3
extern volatile unsigned timer[NTIMERS];  /* each timer decrements every millisecond if > 0 */

/* generic receive buffer for async reads */
extern void buf_put(uint8_t b);
extern int buf_get(void);

/*****************************************************************************
 * Chip/board functions.
 */

/* LEDs */
#define LED_ACTIVITY  1
#define LED_BOOTLOADER  2

#define MAX_DES_LENGTH 20
#define MAX_VERSION_LENGTH 32

#define arraySize(a) (sizeof((a))/sizeof(((a)[0])))
extern void led_on(unsigned led);
extern void led_off(unsigned led);
extern void led_toggle(unsigned led);

/* flash helpers from main_*.c */
extern void board_deinit(void);
extern uint32_t board_get_devices(void);
extern void clock_deinit(void);
extern uint32_t flash_func_sector_size(unsigned sector);
extern void flash_func_erase_sector(unsigned sector, bool force);
extern void flash_func_write_word(uintptr_t address, uint32_t word);
extern uint32_t flash_func_read_word(uintptr_t address);
extern uint32_t flash_func_read_otp(uintptr_t address);
extern uint32_t flash_func_read_sn(uintptr_t address);

/* external (QSPI) flash helpers, only used when BOARD_HAS_EXTF is defined.
 * Offsets passed to these are relative to the start of the external flash. */
extern void board_extf_init(void);                                            /* init QSPI in indirect/command mode */
extern void board_extf_enable_xip(void);                                      /* switch QSPI to memory-mapped mode before app boot */
extern uint32_t extf_func_sector_size(void);                                  /* erase granularity in bytes (uniform) */
extern bool extf_func_start_sector_erase(unsigned sector);                    /* kick off a non-blocking sector erase */
extern bool extf_func_is_busy(void);                                          /* true while an erase/program is in progress */
extern bool extf_func_program(uintptr_t offset, const uint8_t *buffer, unsigned length); /* blocking program of a chunk */
extern uint32_t extf_func_read_word(uintptr_t offset);                        /* read one 32-bit word */

/* Only used when BOARD_EXTF_APP is defined: the chip has no internal flash, so
 * the whole application is in the external flash and runs from RAM. */
struct mtd_dev_s;
extern struct mtd_dev_s *board_extf_mtd_initialize(void);                     /* board code: bring up the external flash */
extern bool board_extf_commit_app(
	void);                                      /* make an uploaded app bootable, after the host verified it */
extern bool board_extf_load_app(void);                                        /* copy the app to APP_LOAD_ADDRESS, false if there is none */

extern void arch_flash_lock(void);
extern void arch_flash_unlock(void);
extern void arch_setvtor(const uint32_t *address);
extern void arch_do_jump(const uint32_t *app_base);
void arch_systic_init(void);
void arch_systic_deinit(void);

extern uint32_t get_mcu_id(void);
int get_mcu_desc(int max, uint8_t *revstr);
extern int check_silicon(void);

int get_version(int max, uint8_t *version_str);

/*****************************************************************************
 * Interface in/output.
 */

extern void cinit(void *config, uint8_t interface);
extern void cfini(void);
extern int cin(uint32_t devices);
extern void cout(uint8_t *buf, unsigned len);

#if !defined(APP_VECTOR_OFFSET)
#  define APP_VECTOR_OFFSET 0
#endif
#define APP_VECTOR_OFFSET_WORDS (APP_VECTOR_OFFSET/sizeof(uint32_t))
