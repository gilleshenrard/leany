/**
 * SPDX-FileCopyrightText: 2026 Gilles Henrard <contact@gilleshenrard.com>
 * SPDX-License-Identifier: MIT
 *
 * @file shared_i2c.c
 * @brief Implement the thread-safe implementation of a shared I²C bus
 * @author Gilles Henrard
 */
#include "shared_i2c.h"

#include <FreeRTOS.h>
#include <semphr.h>
#include <stdint.h>
#include <stm32f103xb.h>

#include "errorstack.h"
#include "hal_i2c.h"

/**
 * @brief Enumeration of all the function ID used in errors
 */
typedef enum : uint8_t {
    kFunctionRead = 1,   ///< readSharedI2Cregisters() function
    kFunctionWrite = 2,  ///< writeSharedI2CRegisters() function
} FunctionCode;

// private functions
static void createMutex();

// constants
static constexpr uint8_t kMutexTimeout_ms = 4U;  ///< Number of milliseconds before a mutex timeout

// state variables
static SemaphoreHandle_t bus_mutex = nullptr;  ///< I²C mutex handle
static StaticSemaphore_t mutex_buffer;         ///< Buffer holding the I²C mutex

/*********************************************************************************************************************************/
/*********************************************************************************************************************************/

/**
 * Burst read data via I²C in a thread-safe manner
 *
 * @param descriptor I²C descriptor to use
 * @param slave_address I²C slave address
 * @param first_register First register to read
 * @param[out] data Data buffer to fill
 * @param nb_bytes Number of bytes to read
 * @retval 0 Success
 * @retval 1 Error while acquiring the bus protection mutex
 * @retval 2 Error while reading I²C registers
 */
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
ErrorCode readSharedI2Cregisters(I2C_TypeDef* descriptor, uint8_t slave_address, uint8_t first_register, uint8_t data[],
                                 uint8_t nb_bytes) {
    if (!bus_mutex) {
        createMutex();
    }

    if (xSemaphoreTake(bus_mutex, pdMS_TO_TICKS(kMutexTimeout_ms)) == pdFALSE) {
        return createErrorCode(kFunctionRead, 1, kErrorError);
    }

    ErrorCode result = readI2Cregisters(descriptor, slave_address, first_register, data, nb_bytes);
    (void)xSemaphoreGive(bus_mutex);

    if (isError(result)) {
        result = pushErrorCode(result, kFunctionRead, 2);
    }

    return result;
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
 * @retval 1 Error while acquiring the bus protection mutex
 * @retval 2 Error while writing I²C registers
 */
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
ErrorCode writeSharedI2CRegisters(I2C_TypeDef* descriptor, uint8_t slave_address, uint8_t first_register,
                                  const uint8_t data[], uint8_t nb_bytes) {
    if (!bus_mutex) {
        createMutex();
    }

    if (xSemaphoreTake(bus_mutex, pdMS_TO_TICKS(kMutexTimeout_ms)) == pdFALSE) {
        return createErrorCode(kFunctionWrite, 1, kErrorError);
    }

    ErrorCode result = writeI2CRegisters(descriptor, slave_address, first_register, data, nb_bytes);
    (void)xSemaphoreGive(bus_mutex);

    if (isError(result)) {
        result = pushErrorCode(result, kFunctionWrite, 2);
    }

    return result;
}

/*********************************************************************************************************************************/
/*********************************************************************************************************************************/

/**
 * Create the mutex protecting the I²C bus
 */
static void createMutex() {
    bus_mutex = xSemaphoreCreateMutexStatic(&mutex_buffer);
    configASSERT(bus_mutex);
}
