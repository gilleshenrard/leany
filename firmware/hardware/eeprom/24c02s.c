/**
 * SPDX-FileCopyrightText: 2026 Gilles Henrard <contact@gilleshenrard.com>
 * SPDX-License-Identifier: MIT
 *
 * @file 24c02s.c
 * @brief Implement the 24C02S EEPROM library
 * @author Gilles Henrard
 *
 * @details
 * Datasheet : https://jlc-prod-smt.oss-eu-central-1.aliyuncs.com/smtDataManualFile/8590906096833933312-C18723540.pdf?response-content-disposition=attachment%3B%20filename%3DC18723540.pdf%3B%20filename%2A%3DUTF-8%27%27C18723540.pdf&x-oss-date=20261126T135224Z&x-oss-expires=1800&x-oss-security-token=CAISgAN1q6Ft5B2yfSjIr5nmDOiFirJx0oGhSWPDg3YkafVYjPGesDz2IHhMdHJsAOodtv0%2FmmhT6PkclqRLcbhpcmfjV%2BZHzLB8qdwihiYI557b16cNrbH4M4H6aXeirtuwDsz9SNTCALjPD3nPii50x5bjaDymRCbLGJaViJlhHLN1Ow6jdmhpCctxLAlvo9NgFxm3D%2Fu2NQPwiWf9FVdhvhEG6Vly8qOi2MaRmFy8yFTx0b0SvJ%2BjYMrmPctoN9JnSdC5mfdzau3a1TJ84gRD0a5wkaVA1zbDs5bfISEIuUzebreLqY03dV4mOvdqIcMe8qigz88fk%2FfIioH6xyxKOexoSCnFTOiiupCcQLPyao9jLu6iayqViY7QaIOTqQohZmkAMwVOasAsI3Ngh4zF97Qt0cVNkXO9gWfLI8DtuMleWiqjVucBEJSgc5lCkRRYwGs1287ugXlSQzo890KPDAEovaKCnZ2ZSfh7Y4sNknI6i%2Bfc2Se2MIkIrlWhwaKWD5sagAGWdjGfJs%2FfBQylrvD9ol53vQZzV8iH2Xm1SBlP6iZhZDALkYOPuqQj3y5oxGNBd9RnTk%2FND9IxMxURR3MlM1WahTkiVswL%2FKnjmNqLYM%2FVm2dTwbSMgF0addM13eDbpuN5ouliJAEKiMw4lBd%2BAE5wq58gQ%2B9F5yjcbQ8ixY74KCAA&x-oss-signature-version=OSS4-HMAC-SHA256&x-oss-credential=STS.NZSGR1gmPeCJKErgvqeztc45R%2F20261126%2Feu-central-1%2Foss%2Faliyun_v4_request&x-oss-signature=7b3b5ff99c6be68261f737df9fecb5f42c0a8a47ec13d2742529a0c2e40041fd
 */
#include "24c02s.h"

#include <main.h>
#include <stdint.h>
#include <stm32f103xb.h>
#include <stm32f1xx_ll_gpio.h>

#include "errorstack.h"
#include "shared_i2c.h"
#include "systick.h"

/**
 * @brief Enumeration of all the function ID used in errors
 */
typedef enum : uint8_t {
    kFunctionRead = 1,   ///< readEEPROMdata() function
    kFunctionWrite = 2,  ///< writeEEPROMdata() function
} FunctionCode;

// constants
static constexpr uint8_t kControlCode = 0b01010000U;            ///< Mandatory control bits, left-shifted
static constexpr uint8_t kUnconnectedChipSelect = 0b00000000U;  ///< Internally connected address bits value
static constexpr uint8_t kWriteCycle_ms = 6U;  ///< Number of milliseconds necessary to finish a write cycle
// cppcheck-suppress badBitmaskCheck
static constexpr uint8_t kSlaveAddress = (kControlCode | kUnconnectedChipSelect);  ///< I²C slave address

// state variables
static I2C_TypeDef* i2c_handle = I2C1;  ///< I²C handle to use with all transmissons

/********************************************************************************************************************************************/
/********************************************************************************************************************************************/

/**
 * Read data on the EEPROM
 *
 * @param memory_address Address of the first byte to read in memory
 * @param[out] data Buffer to which save the bytes read
 * @param nb_data_bytes Number of data bytes to read
 * @retval 0 Success
 * @retval 1 Error while reading data
 */
// cppcheck-suppress unusedFunction
ErrorCode readEEPROMdata(uint8_t memory_address, uint8_t* data, uint8_t nb_data_bytes) {
    ErrorCode result = readSharedI2Cregisters(i2c_handle, kSlaveAddress, memory_address, data, nb_data_bytes);
    if (isError(result)) {
        result = pushErrorCode(result, kFunctionRead, 1);
    }

    return result;
}

/**
 * Write data on the EEPROM
 *
 * @param memory_address Address of the first byte to write in memory
 * @param[out] data Buffer from which write the bytes read
 * @param nb_data_bytes Number of data bytes to write
 * @retval 0 Success
 * @retval 1 Error while writing data
 */
// cppcheck-suppress unusedFunction
ErrorCode writeEEPROMdata(uint8_t memory_address, const uint8_t* data, uint8_t nb_data_bytes) {
    LL_GPIO_ResetOutputPin(EEPROM_WP_GPIO_Port, EEPROM_WP_Pin);
    ErrorCode result = writeSharedI2CRegisters(i2c_handle, kSlaveAddress, memory_address, data, nb_data_bytes);

    // wait for a while after a write for the EEPROM to return to STANDBY mode
    const uint32_t start_wait_tick = getCurrentTick();
    while (!systickTimeout(start_wait_tick, kWriteCycle_ms)) {
    }

    LL_GPIO_SetOutputPin(EEPROM_WP_GPIO_Port, EEPROM_WP_Pin);

    if (isError(result)) {
        result = pushErrorCode(result, kFunctionWrite, 1);
    }

    return result;
}
