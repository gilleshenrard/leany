# SPDX-FileCopyrightText: 2025 Gilles Henrard <contact@gilleshenrard.com>
#
# SPDX-License-Identifier: MIT

#
# Declare the battery library
#
add_library(BATTERY
	bq25619.c
)
target_compile_options(BATTERY PRIVATE ${WARNING_FLAGS})
target_include_directories(BATTERY PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(BATTERY PRIVATE
	utils
	tasks
	hal
	stm32cubemx
)
