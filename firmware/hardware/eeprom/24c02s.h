/**
 * SPDX-FileCopyrightText: 2026 Gilles Henrard <contact@gilleshenrard.com>
 * SPDX-License-Identifier: MIT
 * 
 * @file 24c02s.h
 * @author Gilles Henrard
 */
#ifndef HARDWARE_EEPROM_24C02S_H
#define HARDWARE_EEPROM_24C02S_H
#include <stdint.h>

#include "errorstack.h"

ErrorCode readEEPROMdata(uint8_t memory_address, uint8_t* data, uint8_t nb_data_bytes);
ErrorCode writeEEPROMdata(uint8_t memory_address, const uint8_t* data, uint8_t nb_data_bytes);

#endif  // HARDWARE_EEPROM_24C02S_H
