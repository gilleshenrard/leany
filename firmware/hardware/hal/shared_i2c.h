/**
 * SPDX-FileCopyrightText: 2026 Gilles Henrard <contact@gilleshenrard.com>
 * SPDX-License-Identifier: MIT
 * 
 * @file shared_i2c.h
 * @author Gilles Henrard
 */
#ifndef TASKS_SHARED_I2C_H
#define TASKS_SHARED_I2C_H
#include <stdint.h>
#include <stm32f103xb.h>

#include "errorstack.h"

/**
 * I²C errors
 */
typedef enum : uint8_t {
    kErrorNone = 0,                ///< No I²C error
    kErrorAcknowledgeFailure = 1,  ///< AF : Acknowledge failure
    kErrorArbitrationLost = 2,     ///< ARLO : Arbitration Lost
    kErrorBusError = 3,            ///< BERR : Bus error
    kErrorTimeout = 4,             ///< Transmission timeout
} I2CError;

ErrorCode readSharedI2Cregisters(I2C_TypeDef* descriptor, uint8_t slave_address, uint8_t first_register, uint8_t data[],
                                 uint8_t nb_bytes);
ErrorCode writeSharedI2CRegisters(I2C_TypeDef* descriptor, uint8_t slave_address, uint8_t first_register,
                                  const uint8_t data[], uint8_t nb_bytes);

#endif  //TASKS_SHARED_I2C_H
