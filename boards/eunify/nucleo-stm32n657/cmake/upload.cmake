############################################################################
#
# Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

find_program(OPENOCD openocd)
set(OPENOCD_COMMAND ${OPENOCD} -f ${CMAKE_CURRENT_LIST_DIR}/openocd.cfg)

if("${PX4_BOARD_LABEL}" STREQUAL "bootloader")
	set(RAM_ADDRESS 0x34180400)

	# write the bootloader to the external flash with the on-board ST-LINK
	add_custom_target(upload_stlink
		COMMAND ${OPENOCD_COMMAND} -c "nor_write ${PX4_BOARD_DIR}/extras/${PX4_BOARD}_bootloader.bin"
		DEPENDS px4_bootloader_keep
		USES_TERMINAL
		VERBATIM
	)

else()
	set(RAM_ADDRESS 0x34000400)

	# like upload, but over the ST-LINK virtual COM port instead of USB
	if(fw_package)
		add_custom_target(upload_vcp
			COMMAND ${PYTHON_EXECUTABLE} ${PX4_SOURCE_DIR}/Tools/px4_uploader.py
				--port "/dev/serial/by-id/*STLINK*"
				--baud-flightstack 115200
				${fw_package}
			DEPENDS ${fw_package}
			USES_TERMINAL
			VERBATIM
		)
	endif()
endif()

# load the image into RAM with the on-board ST-LINK, the flash is not used
add_custom_target(upload_ram
	COMMAND ${OPENOCD_COMMAND} -c "ram_load ${PX4_BINARY_DIR}/${PX4_CONFIG}.bin ${RAM_ADDRESS}"
	DEPENDS px4 ${PX4_BINARY_OUTPUT}
	USES_TERMINAL
	VERBATIM
)
