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

typedef enum {
    DMA_NONE = 0,
    DMA_FIRST_HANDLER = 1,
    DMA1_ST0_HANDLER = DMA_FIRST_HANDLER,
    DMA1_ST1_HANDLER,
    DMA_LAST_HANDLER = DMA1_ST1_HANDLER
} dmaIdentifier_e;

#define DMA_Handshake_Rev 0xFU
#define DMA_SRC_HANDSHAKING(hs) ((uint32_t)(((hs) & 0xFU) << 7))
#define DMA_DST_HANDSHAKING(hs) ((uint32_t)(((hs) & 0xFU) << 11))
