/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdio.h>
#include <stdint.h>

#define USE_PARAMETER_GROUPS
#define USE_IMU_CALC

#define IOCFG_OUT_PP         0
#define IOCFG_OUT_OD         0
#define IOCFG_AF_PP          0
#define IOCFG_AF_OD          0
#define IOCFG_IPD            0
#define IOCFG_IPU            0
#define IOCFG_IN_FLOATING    0

#define U_ID_0 0
#define U_ID_1 1
#define U_ID_2 2

#define NOINLINE
#define FAST_CODE
#define FAST_IRQ_HANDLER
#define FAST_CODE_NOINLINE
#define FAST_CODE_NOINLINE_CRITICAL
#define FAST_CODE_PREF
#define FAST_DATA_ZERO_INIT
#define FAST_DATA
#define RAM_CODE

// Unit tests bypass the defaults in target/common_post.h.
#ifndef SDIO_WRITE_CACHE_ATTRIBUTES
#define SDIO_WRITE_CACHE_ATTRIBUTES
#endif


#define PID_PROFILE_COUNT 4
#define CONTROL_RATE_PROFILE_COUNT 4
#define BATTERY_PROFILE_COUNT 3
#define USE_MAG
#define USE_BARO
#define USE_GPS
#define USE_DASHBOARD
#define USE_TELEMETRY
#define USE_LED_STRIP
#define USE_SERVOS
#define USE_TRANSPONDER

#ifndef LED_STRIP_MAX_LENGTH
    #ifdef USE_LED_STRIP_64
        #define LED_STRIP_MAX_LENGTH           64
    #else
        #define LED_STRIP_MAX_LENGTH           32
    #endif
#endif // #ifndef LED_STRIP_MAX_LENGTH

typedef enum
{
    Mode_TEST = 0x0,
    Mode_Out_PP = 0x10
} GPIO_Mode;

typedef enum {RESET = 0, SET = !RESET} FlagStatus, ITStatus;
typedef enum {DISABLE = 0, ENABLE = !DISABLE} FunctionalState;
typedef enum {TEST_IRQ = 0 } IRQn_Type;

typedef struct {
    void* test;
} DMA_TypeDef;

typedef struct {
    void* test;
} DMA_InitTypeDef;

typedef struct {
    void* test;
} DMA_Channel_TypeDef;

uint8_t DMA_GetFlagStatus(void *);
void DMA_Cmd(DMA_Channel_TypeDef*, FunctionalState );
void DMA_ClearFlag(uint32_t);

struct spiResource_s;
struct quadSpiResource_s;
struct octoSpiResource_s;
struct i2cResource_s;

typedef struct USART_TypeDef_s USART_TypeDef;

typedef struct
{
    void* test;
} ADC_TypeDef;

#ifndef SPIDEV_COUNT
#define SPIDEV_COUNT 0
#endif
#ifndef I2CDEV_COUNT
#define I2CDEV_COUNT 0
#endif
#ifndef GYRO_COUNT
#define GYRO_COUNT 1
#endif

#define WS2811_DMA_TC_FLAG (void *)1
#define WS2811_DMA_HANDLER_IDENTIFER 0
#define NVIC_PriorityGroup_2 0x500
#define NVIC_PRIORITY_GROUPING NVIC_PriorityGroup_2
#define NVIC_BUILD_PRIORITY(base,sub) (((((base)<<(4-(7-(NVIC_PRIORITY_GROUPING>>8))))|((sub)&(0x0f>>(7-(NVIC_PRIORITY_GROUPING>>8)))))<<4)&0xf0)
#define NVIC_PRIORITY_BASE(prio) (((prio)>>(4-(7-(NVIC_PRIORITY_GROUPING>>8))))>>4)
#define NVIC_PRIORITY_SUB(prio) (((prio)>>4)&(0x0f>>(7-(NVIC_PRIORITY_GROUPING>>8))))

#define MCU_TYPE_NAME "UNIT_TEST"

#define PLATFORM_CUSTOM_BASEPRI_NB

extern uint8_t atomic_BASEPRI;

static inline uint32_t __get_BASEPRI(void)
{
    return atomic_BASEPRI;
}

static inline void __set_BASEPRI_nb(uint32_t basePri)
{
    atomic_BASEPRI = basePri;
}

static inline void __set_BASEPRI_MAX_nb(uint32_t basePri)
{
    if (basePri && (atomic_BASEPRI == 0 || atomic_BASEPRI > basePri)) {
        atomic_BASEPRI = basePri;
    }
}

#if !defined(ENABLE_ATOMIC_UNMASK_HOOK)
#define ENABLE_ATOMIC_UNMASK_HOOK 0
#endif

#if ENABLE_ATOMIC_UNMASK_HOOK
// runs when all interrupts are unmasked, so that a test can simulate an interrupt that was held off
void atomicUnmaskHook(void);
#endif

static inline void __set_BASEPRI(uint32_t basePri)
{
    __set_BASEPRI_nb(basePri);
    asm volatile ("" : : : "memory");
#if ENABLE_ATOMIC_UNMASK_HOOK
    if (basePri == 0) {
        atomicUnmaskHook();
    }
#endif
}

static inline void __set_BASEPRI_MAX(uint32_t basePri)
{
    __set_BASEPRI_MAX_nb(basePri);
    asm volatile ("" : : : "memory");
}

#include "target.h"

#include "target/common_defaults_post.h"
