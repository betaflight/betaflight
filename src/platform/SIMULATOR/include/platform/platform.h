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

#define IOCFG_OUT_PP        0
#define IOCFG_OUT_OD        0
#define IOCFG_AF_PP         0
#define IOCFG_AF_OD         0
#define IOCFG_IPD           0
#define IOCFG_IPU           0
#define IOCFG_IN_FLOATING   0

#define SPIDEV_COUNT        0

// no serial pins are defined for the simulator
#define SERIAL_TRAIT_PIN_CONFIG 0

#define I2CDEV_COUNT        0

#ifdef _WIN32
// Not in the MinGW-w64 C library
char *strsep(char **stringp, const char *delim);
#define ffs(i) __builtin_ffs(i)
#endif

#if defined(_WIN32) || (defined(__linux__) && !defined(_GNU_SOURCE))
// On Linux, string.h declares strcasestr only with _GNU_SOURCE.
char *strcasestr(const char *haystack, const char *needle);
#endif

#define RUN_LOOP_DELAY_US 50 // max 20khz run loop frequency
#define USE_MAIN_ARGS
#define GYRO_COUNT 1 // 1 Gyro

typedef void* ADC_TypeDef; // Dummy definition for ADC_TypeDef

// NVIC priority utility macros
#define NVIC_PriorityGroup_2 0x500
#define NVIC_PRIORITY_GROUPING NVIC_PriorityGroup_2
#define NVIC_BUILD_PRIORITY(base,sub) (((((base)<<(4-(7-(NVIC_PRIORITY_GROUPING>>8))))|((sub)&(0x0f>>(7-(NVIC_PRIORITY_GROUPING>>8)))))<<4)&0xf0)
#define NVIC_PRIORITY_BASE(prio) (((prio)>>(4-(7-(NVIC_PRIORITY_GROUPING>>8))))>>4)
#define NVIC_PRIORITY_SUB(prio) (((prio)>>4)&(0x0f>>(7-(NVIC_PRIORITY_GROUPING>>8))))

// No interrupts to mask in SITL
#define PLATFORM_CUSTOM_BASEPRI_NB
static inline uint32_t __get_BASEPRI(void) { return 0; }
static inline void __set_BASEPRI(uint32_t basePri) { (void)basePri; }
static inline void __set_BASEPRI_MAX(uint32_t basePri) { (void)basePri; }
static inline void __set_BASEPRI_nb(uint32_t basePri) { (void)basePri; }
static inline void __set_BASEPRI_MAX_nb(uint32_t basePri) { (void)basePri; }
