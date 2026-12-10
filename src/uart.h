/*
 *  Copyright (c) 2026, Texas Instruments Incorporated
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *  2. Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *  3. Neither the name of the copyright holder nor the
 *     names of its contributors may be used to endorse or promote products
 *     derived from this software without specific prior permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 *  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

/**
 * @file
 * @brief
 *   This file declares TI platform-specific UART functions.
 */

#ifndef TI_PLATFORM_UART_H_
#define TI_PLATFORM_UART_H_

#include <stdint.h>
#include <openthread/error.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Write bytes to the debug UART.
 *
 * This function is only available when OPENTHREAD_CONFIG_ENABLE_DEBUG_UART is enabled.
 * It allows writing data to a secondary debug UART (typically on boosterpack pins 2 & 6)
 * while the primary UART handles NCP/CLI traffic. This is useful for capturing OpenThread
 * debug logs in parallel with harness communication.
 *
 * The debug UART is configured via the .syscfg file at:
 *   src/cc23xx_cc27xx/openthread.syscfg (lines ~240-252)
 * and uses UART1 with boosterpack pins as TX/RX.
 *
 * @param[in] aBuf        Pointer to the data bytes to write.
 * @param[in] aBufLength  Number of bytes to write.
 *
 * @retval OT_ERROR_NONE    Successfully wrote bytes to debug UART.
 * @retval OT_ERROR_FAILED  Failed to write bytes (should not normally occur).
 */
otError otSysDebugUart_write_bytes(const uint8_t *aBuf, uint16_t aBufLength);

#ifdef __cplusplus
} // extern "C"
#endif

#endif // TI_PLATFORM_UART_H_
