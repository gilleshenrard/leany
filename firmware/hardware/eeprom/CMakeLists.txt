# SPDX-FileCopyrightText: 2025 Gilles Henrard <contact@gilleshenrard.com>
#
# SPDX-License-Identifier: MIT

#
# Declare the EEPROM library
#
add_library(eeprom
	24c02s.c
)
target_compile_options(eeprom PRIVATE ${WARNING_FLAGS})
target_include_directories(eeprom PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(eeprom PRIVATE
	utils
	tasks
	hal
	stm32cubemx
)
