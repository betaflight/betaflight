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

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define UM324xF
#define USE_SDCARD
#define USE_SDCARD_SDIO
#define GPIO_TypeDef unit_test_unused_GPIO_TypeDef
#include "../platform.h"
#undef GPIO_TypeDef

typedef struct {
    volatile uint32_t DS;
} GPIO_TypeDef;

typedef struct {
    void *test;
} DMA_Stream_TypeDef;

// Host model of the UM324xF SDIO registers that the driver uses.
// Bit positions: UM3241F/UM3247F User Manual, Chapter 33: Secure Digital Input and Output (SDIO).
typedef struct {
    volatile uint32_t CTRL, POWEN, CLKDIV, CLKENA, TIMEOUT, WIDTH, BLKSIZ, BYTCNT;
    volatile uint32_t INTMASK, CMDARG, CMD, RESP0, RESP1, RESP2, RESP3, RINTSTS;
    volatile uint32_t STATUS, FIFOTH, CDETECT, BMOD, PLDMND, DBADDR, IDSTS, IDINTEN, DATA;
} SDIO_TypeDef;

// Each register access first lets the test advance its model of the host.
SDIO_TypeDef *mockSdioAccess(void);
#define SDIO (mockSdioAccess())
#define SDIO_IRQn 47

#define SDIO_CTRL_FIFO_RST                  (1U << 1)
#define SDIO_CTRL_DMA_RST                   (1U << 2)
#define SDIO_CTRL_INT_EN                    (1U << 4)
#define SDIO_CTRL_USE_INTERNAL_DMAC         (1U << 25)
#define SDIO_POWEN_POWER_ENABLE             (1U << 0)
#define SDIO_CLKENA_CLK_EN                  (1U << 0)
#define SDIO_WIDTH_WIDTH0                   (1U << 0)
#define SDIO_CDETECT_CARD_DETECT            (1U << 0)

#define SDIO_CMD_CMD_INDEX                  0x3FU
#define SDIO_CMD_REP_EXPECT                 (1U << 6)
#define SDIO_CMD_REP_LONG                   (1U << 7)
#define SDIO_CMD_CHECK_REP_CRC              (1U << 8)
#define SDIO_CMD_DATA_TRANSFER_EXPECTED     (1U << 9)
#define SDIO_CMD_READ_WRITE                 (1U << 10)
#define SDIO_CMD_SEND_AUTO_STOP             (1U << 12)
#define SDIO_CMD_WAIT_PRV_DATA_FINISH       (1U << 13)
#define SDIO_CMD_STOP_ABORT_CMD             (1U << 14)
#define SDIO_CMD_SEND_INI_SEQ               (1U << 15)
#define SDIO_CMD_UPDATE_CLK                 (1U << 21)
#define SDIO_CMD_START_CMD                  (1U << 31)

#define SDIO_RINTSTS_ACK_ERROR              (1U << 1)
#define SDIO_RINTSTS_CMD_FINISH             (1U << 2)
#define SDIO_RINTSTS_DATA_FINISH            (1U << 3)
#define SDIO_RINTSTS_ACK_CRC_ERROR          (1U << 6)
#define SDIO_RINTSTS_DATA_CRC_ERROR         (1U << 7)
#define SDIO_RINTSTS_ACK_TIMEOUT            (1U << 8)
#define SDIO_RINTSTS_READ_DATA_TIMEOUT      (1U << 9)
#define SDIO_RINTSTS_DATA_LOSS_TIMEOUT      (1U << 10)
#define SDIO_RINTSTS_FIFO_UNDER_OVER_RUN    (1U << 11)
#define SDIO_RINTSTS_HARDLOCK_WRITE_ERROR   (1U << 12)
#define SDIO_RINTSTS_START_BIT_ERROR_BUSY   (1U << 13)
#define SDIO_RINTSTS_OUTO_CMD_FINISH        (1U << 14)
#define SDIO_RINTSTS_FINISH_BIT_ERROR       (1U << 15)

#define SDIO_STATUS_FIFO_RX_MATERMARK       (1U << 0)
#define SDIO_STATUS_FIFO_EMPTY              (1U << 2)
#define SDIO_STATUS_DATA_BUSY               (1U << 9)
#define SDIO_STATUS_DATA_STATE_MACHINE_BUSY (1U << 10)
#define SDIO_STATUS_RESPONSE_INDEX_Pos      11U
#define SDIO_STATUS_RESPONSE_INDEX          (0x3FU << SDIO_STATUS_RESPONSE_INDEX_Pos)

#define SDIO_BMOD_SWR                       (1U << 0)
#define SDIO_BMOD_FB                        (1U << 1)
#define SDIO_BMOD_DE                        (1U << 7)

#define SDIO_IDSTS_TI                       (1U << 0)
#define SDIO_IDSTS_RI                       (1U << 1)
#define SDIO_IDSTS_FBE                      (1U << 2)
#define SDIO_IDSTS_DU                       (1U << 4)
#define SDIO_IDSTS_CES                      (1U << 5)
#define SDIO_IDSTS_NIS                      (1U << 8)
#define SDIO_IDSTS_AIS                      (1U << 9)
#define SDIO_IDINTEN_TI                     (1U << 0)
#define SDIO_IDINTEN_RI                     (1U << 1)
#define SDIO_IDINTEN_FBE                    (1U << 2)
#define SDIO_IDINTEN_NIS                    (1U << 8)
#define SDIO_IDINTEN_AI                     (1U << 9)

#define PC8  0x28
#define PC9  0x29
#define PC10 0x2A
#define PC11 0x2B
#define PC12 0x2C
#define PD2  0x32

#define MODIFY_REG(reg, clearMask, setMask) ((reg) = ((reg) & ~(clearMask)) | (setMask))

uint32_t __get_PRIMASK(void);
void __set_PRIMASK(uint32_t primask);
void __disable_irq(void);
void __DSB(void);
void HAL_NVIC_SetPriority(int irq, int priority, int subpriority);
void HAL_NVIC_EnableIRQ(int irq);
