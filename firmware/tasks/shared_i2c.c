/**
 * SPDX-FileCopyrightText: 2026 Gilles Henrard <contact@gilleshenrard.com>
 * SPDX-License-Identifier: MIT
 *
 * @file shared_i2c.c
 * @brief Implement the thread-safe implementation of a shared I²C bus
 * @author Gilles Henrard
 */
#include "shared_i2c.h"

#include <stdint.h>
#include <stm32f103xb.h>

#include "errorstack.h"
#include "hal_i2c.h"

/**
 * Burst read data via I²C in a thread-safe manner
 *
 * @param descriptor I²C descriptor to use
 * @param slave_address I²C slave address
 * @param first_register First register to read
 * @param[out] data Data buffer to fill
 * @param nb_bytes Number of bytes to read
 * @retval 0 Success
 */
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
ErrorCode readSharedI2Cregisters(I2C_TypeDef* descriptor, uint8_t slave_address, uint8_t first_register, uint8_t data[],
                                 uint8_t nb_bytes) {
    return readI2Cregisters(descriptor, slave_address, first_register, data, nb_bytes);
}

/**
 * Burst-write data to registers in a thread-safe manner
 *
 * @param descriptor I²C descriptor to use
 * @param slave_address I²C slave address
 * @param first_register Number of the first register to which write data
 * @param data Data to write
 * @param nb_bytes Number of bytes of data to write
 * @retval 0 Success
 */
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
ErrorCode writeSharedI2CRegisters(I2C_TypeDef* descriptor, uint8_t slave_address, uint8_t first_register,
                                  const uint8_t data[], uint8_t nb_bytes) {
    return writeI2CRegisters(descriptor, slave_address, first_register, data, nb_bytes);
}
