/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Authors:
 * jflyper - Refactoring, cleanup and made pin-configurable
 * Dominic Clifton - Serial port abstraction, Separation of common STM32 code for cleanflight, various cleanups.
 * Hamasaki/Timecop - Initial baseflight code
*/
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "platform.h"

#include "build/debug.h"

#ifdef USE_UART

#include "build/build_config.h"
#include "build/atomic.h"

#include "common/utils.h"
#include "drivers/inverter.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/dma.h"
#include "platform/rcc.h"

#include "drivers/serial.h"
#include "drivers/serial_impl.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"

#ifdef USE_HAL_DRIVER
#include "platform/serial_uart_bidir.h"
struct uartHalHandle_s {
    UART_HandleTypeDef hal;
};
static struct uartHalHandle_s uartHalHandles[UARTDEV_COUNT];
#endif

#if defined(USE_UART7) || defined(USE_UART8)
// USART7/USART8 are the SAM-style USART IP, a different register layout from
// the UART_EX IP of UART1-6. They need no persistent handle: HAL_USART_Init
// only writes peripheral registers, and all run-time touch points go through
// the instance registers directly (like the __HAL_UART_EX_* macros do for
// UART1-6). Init uses a stack handle, so nothing is stored here.
#include "um324xx_hal_usart.h"

// The SDK driver calls this but never defines it. Clock enable and pin muxing
// are handled by the generic serial layer via the uartHardware table (rcc tag,
// IOConfigGPIOAF), so the MSP hook has nothing left to do.
void HAL_USART_MspInit(USART_HandleTypeDef *husart)
{
    UNUSED(husart);
}

static bool uartSamInstance(const uartPort_t *uartPort, USART_TypeDef **usart)
{
#ifdef USE_UART7
    if (uartPort->USARTx == (usartResource_t *)USART7) {
        *usart = USART7;
        return true;
    }
#endif
#ifdef USE_UART8
    if (uartPort->USARTx == (usartResource_t *)USART8) {
        *usart = USART8;
        return true;
    }
#endif
    return false;
}
#endif

#define __HAL_UART_EX_GET_IT(__HANDLE__, __INTERRUPT__)   ((READ_BIT((__HANDLE__)->Instance->IER, __INTERRUPT__) == (__INTERRUPT__)) ? SET : RESET) //((((__HANDLE__)->Instance->IER) &  (__INTERRUPT__)) ? SET : RESET)

#if UART_TRAIT_PINSWAP
static void uartConfigurePinSwap(uartPort_t *uartPort)
{
    UNUSED(uartPort);
}
#endif

uartPort_t *serialUART(uartDevice_t *uartdev, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    if ((options & SERIAL_BIDIR) && !uartBidirCanOpen(uartdev, baudRate)) {
        return NULL;
    }

    uartPort_t *s = &uartdev->port;
    const uartHardware_t *hardware = uartdev->hardware;

    s->port.vTable = uartVTable;
    s->port.baudRate = baudRate;
    s->port.rxBuffer = hardware->rxBuffer;
    s->port.txBuffer = hardware->txBuffer;
    s->port.rxBufferSize = hardware->rxBufferSize;
    s->port.txBufferSize = hardware->txBufferSize;
    s->USARTx = hardware->reg;
    s->checkUsartTxOutput = checkUsartTxOutput;

    if (hardware->rcc) {
        RCC_ClockCmd(hardware->rcc, ENABLE);
    }

#ifdef USE_DMA
    // UM32 uses interrupts for UART RX and TX.
    s->rxDMAResource = NULL;
    s->txDMAResource = NULL;
    s->txDMAEmpty = true;
#endif

    const IO_t txIO = IOGetByTag(uartdev->tx.pin);
    const IO_t rxIO = IOGetByTag(uartdev->rx.pin);
    const serialPortIdentifier_e identifier = s->port.identifier;
    const int ownerIndex = serialOwnerIndex(identifier);
    const resourceOwner_e ownerTxRx = serialOwnerTxRx(identifier);

    uartdev->txPinState = TX_PIN_IGNORE;
    if (options & SERIAL_BIDIR) {
        IOInit(txIO, ownerTxRx, ownerIndex);
        // uartReconfigure() applies the idle pull. The TX alternate function is used only while transmitting.
        IOConfigGPIO(txIO, IOCFG_IN_FLOATING);
    } else {
        if ((mode & MODE_TX) && txIO) {
            IOInit(txIO, ownerTxRx, ownerIndex);
            if (options & SERIAL_CHECK_TX) {
                uartdev->txPinState = TX_PIN_ACTIVE;
                uartTxMonitor(s);
            } else {
                IOConfigGPIOAF(txIO, IOCFG_AF_PP, hardware->af);
            }
        }
        if ((mode & MODE_RX) && rxIO) {
            IOInit(rxIO, ownerTxRx + 1, ownerIndex);
            IOConfigGPIOAF(rxIO, IOCFG_AF_PP, hardware->af);
        }
    }

    HAL_NVIC_SetPriority(hardware->irqn, NVIC_PRIORITY_BASE(hardware->rxPriority), NVIC_PRIORITY_SUB(hardware->rxPriority));
    HAL_NVIC_EnableIRQ(hardware->irqn);
    return s;
}

void uartEnableTxInterrupt(uartPort_t *uartPort)
{
#if defined(USE_UART7) || defined(USE_UART8)
    USART_TypeDef *usart;
    if (uartSamInstance(uartPort, &usart)) {
        // IER is write-only on the SAM-style USART.
        usart->IER = USART_IER_TXRDY;
        return;
    }
#endif

    UART_HandleTypeDef handle = { .Instance = (UART_TypeDef *)uartPort->USARTx };
    __HAL_UART_ENABLE_IT(&handle, UART_EX_IT_ETBEI);
}

// XXX uartReconfigure does not handle resource management properly.

void uartReconfigure(uartPort_t *uartPort)
{
    const uartDeviceIdx_e deviceIdx = uartDeviceIdxFromIdentifier(uartPort->port.identifier);
    if (deviceIdx == UARTDEV_INVALID) {
        return;
    }

#ifdef USE_INVERTER
    // Set the board-level inverter before enabling RX.
    enableInverter(uartPort->port.identifier, uartPort->port.options & SERIAL_INVERTED);
#endif

#if defined(USE_UART7) || defined(USE_UART8)
    USART_TypeDef *usartSam;
    if (uartSamInstance(uartPort, &usartSam)) {
        uartBidirConfigure(uartPort);
        USART_HandleTypeDef handle = { 0 };
        handle.Instance = usartSam;
        handle.Init.BaudRate = uartPort->port.baudRate;
        handle.Init.WordLength = USART_WORDLENGTH_8B;
        handle.Init.StopBits = (uartPort->port.options & SERIAL_STOPBITS_2) ? USART_STOPBITS_2 : USART_STOPBITS_1;
        handle.Init.Parity = (uartPort->port.options & SERIAL_PARITY_EVEN) ? USART_PARITY_EVEN : USART_PARITY_NONE;
        // The UART_EX IP of UART1-6 has no TXEN/RXEN concept — its
        // transmitters are always on. Enable both directions unconditionally
        // so USART7/8 behaves the same regardless of how the port was opened
        // (an RX-only protocol would otherwise leave the transmitter dead).
        handle.Init.Mode = USART_MODE_TX_RX;
        handle.Init.HwFlowCtl = USART_HWCONTROL_NONE;
        handle.Init.OverSampling = USART_OVERSAMPLING_16;

        HAL_USART_Init(&handle);

        if (uartPort->port.mode & MODE_RX) {
            usartSam->IER = USART_IER_RXRDY;
        } else {
            usartSam->IDR = USART_IDR_RXRDY;
        }

        // TX interrupt stays masked until the first byte is queued, mirroring
        // the UART_EX path where ETBEI is armed on demand (uartEnableTxInterrupt).
        return;
    }
#endif

    UART_HandleTypeDef *pHandle = &uartHalHandles[deviceIdx].hal;

    pHandle->Instance = (UART_TypeDef *)uartPort->USARTx;
    pHandle->Init.BaudRate = uartPort->port.baudRate;
    // UART_EX LCR.DLS counts data bits. LCR.PEN and LCR.EPS configure parity separately.
    pHandle->Init.WordLength = UART_EX_WORDLENGTH_8B;
    pHandle->Init.StopBits = (uartPort->port.options & SERIAL_STOPBITS_2) ? UART_EX_STOPBITS_2 : UART_EX_STOPBITS_1;
    pHandle->Init.Parity = (uartPort->port.options & SERIAL_PARITY_EVEN) ? UART_EX_PARITY_EVEN : UART_EX_PARITY_NONE;
    pHandle->Init.HwFlowCtl = UART_EX_HWCONTROL_NONE;

    ATOMIC_BLOCK(NVIC_PRIO_SERIALUART1) {
        uartBidirConfigure(uartPort);
        HAL_UART_EX_Init(pHandle);

        if (uartPort->port.mode & MODE_RX) {
            __HAL_UART_EX_ENABLE_IT(pHandle, UART_EX_IT_ERBFI);
        } else {
            __HAL_UART_EX_DISABLE_IT(pHandle, UART_EX_IT_ERBFI);
        }
    }
    // TX interrupts are enabled when data is queued.
}

bool checkUsartTxOutput(uartPort_t *s)
{
    uartDevice_t *uart = container_of(s, uartDevice_t, port);
    IO_t txIO = IOGetByTag(uart->tx.pin);

    if ((uart->txPinState == TX_PIN_MONITOR) && txIO) {
        if (IORead(txIO)) {
            // TX is high so we're good to transmit

            // Enable USART TX output
            uart->txPinState = TX_PIN_ACTIVE;
            IOConfigGPIOAF(txIO, IOCFG_AF_PP, uart->hardware->af);

            // Enable the UART transmitter
            //SET_BIT(s->USARTx->CR1, USART_CR1_TE);

            return true;
        } else {
            // TX line is pulled low so don't enable USART TX
            return false;
        }
    }

    return true;
}

void uartTxMonitor(uartPort_t *s)
{
    uartDevice_t *uart = container_of(s, uartDevice_t, port);

    if (uart->txPinState == TX_PIN_ACTIVE) {
        IO_t txIO = IOGetByTag(uart->tx.pin);

        // Disable the UART transmitter
        //CLEAR_BIT(s->USARTx->CR1, USART_CR1_TE);

        // Switch TX to an input with pullup so it's state can be monitored
        uart->txPinState = TX_PIN_MONITOR;
        IOConfigGPIO(txIO, IOCFG_IPU);
    }
}

#ifdef USE_DMA
// Required by the shared UART layer. UM32 exposes no UART DMA resources.
void uartTryStartTxDMA(uartPort_t *s)
{
    UNUSED(s);
}

void uartDmaIrqHandler(dmaChannelDescriptor_t* descriptor)
{
    UNUSED(descriptor);
}
#endif

void uartIrqHandler(uartPort_t *s)
{
    const uartDeviceIdx_e deviceIdx = uartDeviceIdxFromIdentifier(s->port.identifier);
    if (deviceIdx == UARTDEV_INVALID) {
        return;
    }

#if defined(USE_UART7) || defined(USE_UART8)
    USART_TypeDef *usartSam;
    if (uartSamInstance(s, &usartSam)) {
        const uint32_t csr = READ_REG(usartSam->CSR);
        const uint32_t imr = READ_REG(usartSam->IMR);

        if (csr & (USART_CSR_OVRE | USART_CSR_PARE | USART_CSR_FRAME)) {
            // Clear the error status and discard any pending byte from this snapshot.
            WRITE_REG(usartSam->CR, USART_CR_RSTSTA);
            if (csr & USART_CSR_RXRDY) {
                (void)READ_REG(usartSam->RHR);
            }
        } else if ((csr & USART_CSR_RXRDY) && (imr & USART_IMR_RXRDY)) {
            const uint8_t rbyte = (uint8_t)(READ_REG(usartSam->RHR) & 0xff);

            if (uartBidirIsTransmitting(s)) {
                // Ignore receiver noise while its pad is disconnected.
            } else if (s->port.rxCallback) {
                s->port.rxCallback(rbyte, s->port.rxCallbackData);
            } else {
                s->port.rxBuffer[s->port.rxBufferHead] = rbyte;
                s->port.rxBufferHead = (s->port.rxBufferHead + 1) % s->port.rxBufferSize;
            }
        }

        if (((csr & USART_CSR_TXRDY) != 0) && ((imr & USART_IER_TXRDY) != 0)) {
            if (s->port.txBufferTail != s->port.txBufferHead) {
                if (!uartBidirStart(s)) {
                    s->port.txBufferTail = s->port.txBufferHead;
                    usartSam->IDR = USART_IER_TXRDY;
                    return;
                }
                WRITE_REG(usartSam->THR, s->port.txBuffer[s->port.txBufferTail]);
                s->port.txBufferTail = (s->port.txBufferTail + 1) % s->port.txBufferSize;
            } else {
                usartSam->IDR = USART_IER_TXRDY;
                uartBidirDrain(s);
            }
        }
        return;
    }
#endif

    UART_HandleTypeDef *pHandle = &uartHalHandles[deviceIdx].hal;

    pHandle->Instance = (UART_TypeDef *)s->USARTx;

	uint32_t usrflags   = READ_REG(pHandle->Instance->USR);
    uint32_t lsrflags   = READ_REG(pHandle->Instance->LSR) | uartBidirTakeErrors(s);
    uint32_t ierits     = READ_REG(pHandle->Instance->IER);
    uint32_t errorflags = 0x00U;
//    uint32_t dmarequest = 0x00U;

    /* If no error occurs */
    uint8_t rbyte = 0;
    errorflags = (lsrflags & (uint32_t)(UART_EX_LSR_OE | UART_EX_LSR_PE | UART_EX_LSR_FE | UART_EX_LSR_RFE));
    if (errorflags == RESET){
        /* UART in mode Receiver ---------------------------------------------------*/
        if ((usrflags & UART_EX_USR_RFNE) && (ierits & UART_EX_IER_ERBFI)) {
            rbyte = (uint8_t)(pHandle->Instance->RBR & (uint8_t)0xff);

            if (!uartBidirIsTransmitting(s)) {
                if (s->port.rxCallback) {
                    s->port.rxCallback(rbyte, s->port.rxCallbackData);
                } else {
                    s->port.rxBuffer[s->port.rxBufferHead] = rbyte;
                    s->port.rxBufferHead = (s->port.rxBufferHead + 1) % s->port.rxBufferSize;
                }
                if (s->port.idleCallback) {
                    uartBidirRxActivity(s);
                }
            }
        }
    }else{
        rbyte = (uint8_t)(pHandle->Instance->RBR & (uint8_t)0xff);
    }


    if ((usrflags & UART_EX_USR_TFE) && (ierits & UART_EX_IER_ETBEI)) {
        if (s->port.txBufferTail != s->port.txBufferHead) {
            if (!uartBidirStart(s)) {
                s->port.txBufferTail = s->port.txBufferHead;
                __HAL_UART_EX_DISABLE_IT(pHandle, UART_EX_IT_ETBEI);
                return;
            }
            pHandle->Instance->THR = (uint8_t)(s->port.txBuffer[s->port.txBufferTail] & (uint8_t)0xff);
            s->port.txBufferTail = (s->port.txBufferTail + 1) % s->port.txBufferSize;
        } else {
            __HAL_UART_EX_DISABLE_IT(pHandle, UART_EX_IT_ETBEI);
            uartBidirDrain(s);
        }
    }
}
#endif // USE_UART
