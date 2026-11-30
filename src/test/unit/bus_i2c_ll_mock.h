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
#include <stdint.h>

// Model just the register flags touched by the STM32 LL IRQ handlers.
typedef struct { uint32_t CR1, CR2, flags, tx, rx, count, direction; } I2C_TypeDef;
enum { LL_I2C_ADDRSLAVE_7BIT, LL_I2C_MODE_SOFTEND, LL_I2C_MODE_AUTOEND,
    LL_I2C_GENERATE_START_READ, LL_I2C_GENERATE_START_WRITE };
#define I2C_CR1_TXIE (1U << 0)
#define I2C_CR1_RXIE (1U << 1)
#define I2C_CR1_TCIE (1U << 2)
#define I2C_CR1_STOPIE (1U << 3)
#define I2C_CR1_NACKIE (1U << 4)
#define I2C_CR1_ERRIE (1U << 5)
#define MOCK_IT(n) \
    static inline int LL_I2C_IsEnabledIT_##n(I2C_TypeDef *p) { return !!(p->CR1 & I2C_CR1_##n##IE); } \
    static inline void LL_I2C_DisableIT_##n(I2C_TypeDef *p) { p->CR1 &= ~I2C_CR1_##n##IE; }
MOCK_IT(TX) MOCK_IT(RX) MOCK_IT(TC) MOCK_IT(STOP) MOCK_IT(NACK) MOCK_IT(ERR)
#define LL_I2C_EnableIT_RX(p) ((p)->CR1 |= I2C_CR1_RXIE)
#define MOCK_FLAG(n, bit) enum { flag_##n = 1U << bit }; \
    static inline int LL_I2C_IsActiveFlag_##n(I2C_TypeDef *p) { return !!(p->flags & flag_##n); } \
    static inline void LL_I2C_ClearFlag_##n(I2C_TypeDef *p) { p->flags &= ~flag_##n; }
MOCK_FLAG(TXIS, 0) MOCK_FLAG(RXNE, 1) MOCK_FLAG(TC, 2) MOCK_FLAG(STOP, 3)
MOCK_FLAG(NACK, 4) MOCK_FLAG(TXE, 5) MOCK_FLAG(BERR, 6) MOCK_FLAG(ARLO, 7) MOCK_FLAG(OVR, 8)
#define LL_I2C_TransmitData8(p, v) ((p)->tx = (v))
#define LL_I2C_ReceiveData8(p) ((p)->rx)
#define LL_I2C_HandleTransfer(p, addr, width, len, mode, dir) do { (void)(addr); (p)->count = (len); (p)->direction = (dir); } while (0)
#define LL_I2C_Disable(p) ((void)(p))
#define LL_I2C_Enable(p) ((void)(p))
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __NOP() ((void)0)
#define HAL_NVIC_DisableIRQ(irq) ((void)(irq))
#define HAL_NVIC_EnableIRQ(irq) ((void)(irq))
