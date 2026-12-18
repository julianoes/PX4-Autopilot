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
 * @file flash.c
 *
 * Flash access of the bootloader on the STM32N6.
 *
 * The chip has no internal flash. The boot ROM copies the bootloader from the
 * external flash to the RAM and starts it, and the bootloader does the same
 * with the application. Uploads use the external flash (EXTF_*) commands.
 */

#include <px4_platform_common/px4_config.h>

#include "hw_config.h"

#include <string.h>

#include <nuttx/mtd/mtd.h>

#include "bl.h"

/* Program in whole pages only: the flash computes its ECC over 16 bytes, which
 * must not be programmed twice. */
#define PAGE_SIZE	256

/* the app is a whole number of these */
#define SECTOR_SIZE	4096

static_assert((EXTF_APP_OFFSET % SECTOR_SIZE) == 0, "EXTF_APP_OFFSET not aligned to an erase sector");
static_assert((EXTF_SIZE % SECTOR_SIZE) == 0, "EXTF_SIZE not a multiple of the erase sector");

static struct mtd_dev_s *_mtd;

static uint8_t _page[PAGE_SIZE];	/* page being filled by extf_func_program() */
static uint32_t _page_index;
static uint32_t _page_len;

/* The first page of the app has its vector table. It is held back until the host
 * has verified the upload, so that an interrupted one is never started. */
static uint8_t _first_page[PAGE_SIZE];
static bool _first_page_pending;

static uint8_t _read_page[PAGE_SIZE];
static uint32_t _read_index = UINT32_MAX;

static bool write_page(uint32_t index, const uint8_t *data)
{
	const off_t block = EXTF_APP_OFFSET / PAGE_SIZE + index;

	_read_index = UINT32_MAX;
	return MTD_BWRITE(_mtd, block, 1, data) == 1;
}

static bool flush_page(void)
{
	if (_page_len == 0) {
		return true;
	}

	memset(&_page[_page_len], 0xff, PAGE_SIZE - _page_len);
	_page_len = 0;

	if (_page_index == 0) {
		memcpy(_first_page, _page, PAGE_SIZE);
		_first_page_pending = true;
		return true;
	}

	return write_page(_page_index, _page);
}

void board_extf_init(void)
{
	_mtd = board_extf_mtd_initialize();
}

uint32_t extf_func_sector_size(void)
{
	return SECTOR_SIZE;
}

bool extf_func_start_sector_erase(unsigned sector)
{
	if (_mtd == NULL || sector >= EXTF_SIZE / SECTOR_SIZE) {
		return false;
	}

	/* drop what is left of an earlier upload */
	_page_len = 0;
	_first_page_pending = false;
	_read_index = UINT32_MAX;

	return MTD_ERASE(_mtd, EXTF_APP_OFFSET / SECTOR_SIZE + sector, 1) == 1;
}

bool extf_func_is_busy(void)
{
	/* the MTD driver waits for the erase to finish */
	return false;
}

bool extf_func_program(uintptr_t offset, const uint8_t *buffer, unsigned length)
{
	if (_mtd == NULL || offset > EXTF_SIZE || length > EXTF_SIZE - offset) {
		return false;
	}

	for (unsigned i = 0; i < length; i++) {
		const uint32_t index = (offset + i) / PAGE_SIZE;

		/* bl.c programs sequentially */
		if ((offset + i) % PAGE_SIZE != _page_len) {
			return false;
		}

		_page_index = index;
		_page[_page_len++] = buffer[i];

		if (_page_len == PAGE_SIZE && !flush_page()) {
			return false;
		}
	}

	return true;
}

uint32_t extf_func_read_word(uintptr_t offset)
{
	uint32_t word = 0;

	/* the host only reads back once it has sent everything */
	if (_mtd == NULL || offset > EXTF_SIZE - sizeof(word) || !flush_page()) {
		return word;
	}

	const uint32_t index = offset / PAGE_SIZE;

	if (index == 0 && _first_page_pending) {
		memcpy(&word, &_first_page[offset], sizeof(word));
		return word;
	}

	if (index != _read_index) {
		_read_index = UINT32_MAX;

		if (MTD_BREAD(_mtd, EXTF_APP_OFFSET / PAGE_SIZE + index, 1, _read_page) != 1) {
			return word;
		}

		_read_index = index;
	}

	memcpy(&word, &_read_page[offset % PAGE_SIZE], sizeof(word));
	return word;
}

bool board_extf_commit_app(void)
{
	if (!flush_page()) {
		return false;
	}

	if (!_first_page_pending) {
		return true;
	}

	uint8_t check[PAGE_SIZE];

	if (!write_page(0, _first_page)
	    || MTD_BREAD(_mtd, EXTF_APP_OFFSET / PAGE_SIZE, 1, check) != 1
	    || memcmp(check, _first_page, PAGE_SIZE) != 0) {
		return false;
	}

	_first_page_pending = false;
	return true;
}

bool board_extf_load_app(void)
{
	uint32_t *const app = (uint32_t *)APP_LOAD_ADDRESS;

	if (_mtd == NULL || MTD_READ(_mtd, EXTF_APP_OFFSET, PAGE_SIZE, (uint8_t *)app) != PAGE_SIZE) {
		return false;
	}

	/* erased, or the upload was not completed */
	if (app[0] == UINT32_MAX) {
		return false;
	}

	return MTD_READ(_mtd, EXTF_APP_OFFSET, EXTF_SIZE, (uint8_t *)app) == EXTF_SIZE;
}

/* There is no internal flash, its size is reported as 0 */

void arch_flash_lock(void)
{
}

void arch_flash_unlock(void)
{
}

ssize_t arch_flash_write(uintptr_t address, const void *buffer, size_t buflen)
{
	return -1;
}

uint32_t flash_func_sector_size(unsigned sector)
{
	return 0;
}

void flash_func_erase_sector(unsigned sector, bool force)
{
}

void flash_func_write_word(uintptr_t address, uint32_t word)
{
}

uint32_t flash_func_read_word(uintptr_t address)
{
	return UINT32_MAX;
}
