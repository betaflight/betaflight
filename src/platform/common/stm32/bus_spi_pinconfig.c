/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_SPI

#include "build/debug.h"

#include "drivers/bus_spi_types.h"
#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/dma.h"
#include "platform/dma.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "platform/rcc.h"

#include "pg/bus_spi.h"

const spiHardware_t spiHardware[] = {
#ifdef STM32F4
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5) },
            { DEFIO_TAG_E(PB3) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6) },
            { DEFIO_TAG_E(PB4) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7) },
            { DEFIO_TAG_E(PB5) },
        },
        .af = GPIO_AF_SPI1,
        .rcc = RCC_APB2(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PB10) },
            { DEFIO_TAG_E(PB13) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB14) },
            { DEFIO_TAG_E(PC2) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15) },
            { DEFIO_TAG_E(PC3) },
        },
        .af = GPIO_AF_SPI2,
        .rcc = RCC_APB1(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3) },
            { DEFIO_TAG_E(PC10) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4) },
            { DEFIO_TAG_E(PC11) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB5) },
            { DEFIO_TAG_E(PD6) },
            { DEFIO_TAG_E(PC12) },
        },
        .af = GPIO_AF_SPI3,
        .rcc = RCC_APB1(SPI3),
    },
#endif
#ifdef STM32F7
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB3), GPIO_AF5_SPI1 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB4), GPIO_AF5_SPI1 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB5), GPIO_AF5_SPI1 },
        },
        .rcc = RCC_APB2(SPI1),
        .dmaIrqHandler = DMA2_ST3_HANDLER,
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PA9), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB10), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB13), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PD3), GPIO_AF5_SPI2 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB14), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC2), GPIO_AF5_SPI2 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC1), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC3), GPIO_AF5_SPI2 },
        },
        .rcc = RCC_APB1(SPI2),
        .dmaIrqHandler = DMA1_ST4_HANDLER,
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC10), GPIO_AF6_SPI3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC11), GPIO_AF6_SPI3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB2), GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PB5), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC12), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PD6), GPIO_AF5_SPI3 },
        },
        .rcc = RCC_APB1(SPI3),
        .dmaIrqHandler = DMA1_ST7_HANDLER,
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PE2), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE12), GPIO_AF5_SPI4 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PE5), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE13), GPIO_AF5_SPI4 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PE6), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE14), GPIO_AF5_SPI4 },
        },
        .rcc = RCC_APB2(SPI4),
        .dmaIrqHandler = DMA2_ST1_HANDLER,
    },
#endif
#ifdef STM32H7
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB3), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PG11), GPIO_AF5_SPI1 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB4), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PG9), GPIO_AF5_SPI1 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PD7), GPIO_AF5_SPI1 },
        },
        .rcc = RCC_APB2(SPI1),
        //.dmaIrqHandler = DMA2_ST3_HANDLER,
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PA9), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PA12), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB10), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB13), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PD3), GPIO_AF5_SPI2 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB14), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC2), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PI2), GPIO_AF5_SPI2 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC1), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC3), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PI3), GPIO_AF5_SPI2 },
        },
        .rcc = RCC_APB1L(SPI2),
        //.dmaIrqHandler = DMA1_ST4_HANDLER,
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC10), GPIO_AF6_SPI3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC11), GPIO_AF6_SPI3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB2), GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PB5), GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PC12), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PD6), GPIO_AF5_SPI3 },
        },
        .rcc = RCC_APB1L(SPI3),
        //.dmaIrqHandler = DMA1_ST7_HANDLER,
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PE2), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE12), GPIO_AF5_SPI4 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PE5), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE13), GPIO_AF5_SPI4 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PE6), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE14), GPIO_AF5_SPI4 },
        },
        .rcc = RCC_APB2(SPI4),
        //.dmaIrqHandler = DMA2_ST1_HANDLER,
    },
    {
        .device = SPIDEV_5,
        .reg = (spiResource_t *)SPI5,
        .sckPins = {
            { DEFIO_TAG_E(PF7), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PH6), GPIO_AF5_SPI5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PF8), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PH7), GPIO_AF5_SPI5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PF9), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PF11), GPIO_AF5_SPI5 },
        },
        .rcc = RCC_APB2(SPI5),
        //.dmaIrqHandler = DMA2_ST1_HANDLER,
    },
    {
        .device = SPIDEV_6,
        .reg = (spiResource_t *)SPI6,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PB3), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PG13), GPIO_AF5_SPI6 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PB4), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PG12), GPIO_AF5_SPI6 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PB5), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PG14), GPIO_AF5_SPI6 },
        },
        .rcc = RCC_APB4(SPI6),
        //.dmaIrqHandler = DMA2_ST1_HANDLER,
    },
#endif
#ifdef STM32H5
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB3), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PG11), GPIO_AF5_SPI1 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB4), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PG9), GPIO_AF5_SPI1 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PD7), GPIO_AF5_SPI1 },
        },
        .rcc = RCC_APB2(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PA9), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PA12), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB10), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB13), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PD3), GPIO_AF5_SPI2 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB14), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC2), GPIO_AF5_SPI2 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC1), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC3), GPIO_AF5_SPI2 },
        },
        .rcc = RCC_APB1L(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC10), GPIO_AF6_SPI3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC11), GPIO_AF6_SPI3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB2), GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PB5), GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PC12), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PD6), GPIO_AF5_SPI3 },
        },
        .rcc = RCC_APB1L(SPI3),
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PE2), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE12), GPIO_AF5_SPI4 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PE5), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE13), GPIO_AF5_SPI4 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PE6), GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE14), GPIO_AF5_SPI4 },
        },
        .rcc = RCC_APB2(SPI4),
    },
    {
        .device = SPIDEV_5,
        .reg = (spiResource_t *)SPI5,
        .sckPins = {
            { DEFIO_TAG_E(PF7), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PH6), GPIO_AF5_SPI5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PF8), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PH7), GPIO_AF5_SPI5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PF9), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PF11), GPIO_AF5_SPI5 },
        },
        .rcc = RCC_APB3(SPI5),
    },
    {
        .device = SPIDEV_6,
        .reg = (spiResource_t *)SPI6,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PB3), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PG13), GPIO_AF5_SPI6 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PB4), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PG12), GPIO_AF5_SPI6 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PB5), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PG14), GPIO_AF5_SPI6 },
        },
        .rcc = RCC_APB2(SPI6),
    },
#endif
#ifdef STM32N6
    // AF map: DS14791 Rev 9 Table 19/20 (mirrored in ~/src/ref/n6_af.md).
    // Ports P and Q are intentionally absent from BF IO; PP8/PP9 SPI2 pads omitted.
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB9), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PC0), GPIO_AF5_SPI1 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB4), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB8), GPIO_AF5_SPI1 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PC3), GPIO_AF5_SPI1 },
        },
        .rcc = RCC_APB2(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PA9),  GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PA12), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB10), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PF2),  GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PG10), GPIO_AF5_SPI2 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PC4),  GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PD6),  GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PD11), GPIO_AF5_SPI2 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PD2), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PD7), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PG8), GPIO_AF5_SPI2 },
        },
        .rcc = RCC_APB1(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PC0),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC10), GPIO_AF6_SPI3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC11), GPIO_AF6_SPI3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB2),  GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PB5),  GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PC2),  GPIO_AF5_SPI3 },
            { DEFIO_TAG_E(PC12), GPIO_AF6_SPI3 },
        },
        .rcc = RCC_APB1(SPI3),
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PE2),  GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE12), GPIO_AF5_SPI4 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB6),  GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE13), GPIO_AF5_SPI4 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB7),  GPIO_AF5_SPI4 },
            { DEFIO_TAG_E(PE14), GPIO_AF5_SPI4 },
        },
        .rcc = RCC_APB2(SPI4),
    },
    {
        .device = SPIDEV_5,
        .reg = (spiResource_t *)SPI5,
        .sckPins = {
            { DEFIO_TAG_E(PE15), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PF15), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PG12), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PH5),  GPIO_AF5_SPI5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PD4),  GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PF12), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PG1),  GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PH8),  GPIO_AF5_SPI5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA4),  GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PF11), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PF14), GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PG2),  GPIO_AF5_SPI5 },
            { DEFIO_TAG_E(PH7),  GPIO_AF5_SPI5 },
        },
        .rcc = RCC_APB2(SPI5),
    },
    {
        .device = SPIDEV_6,
        .reg = (spiResource_t *)SPI6,
        .sckPins = {
            { DEFIO_TAG_E(PA5),  GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PB13), GPIO_AF5_SPI6 },
            { DEFIO_TAG_E(PC0),  GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PC12), GPIO_AF5_SPI6 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PE4), GPIO_AF5_SPI6 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7),  GPIO_AF8_SPI6 },
            { DEFIO_TAG_E(PG14), GPIO_AF5_SPI6 },
        },
        .rcc = RCC_APB4(SPI6),
    },
#endif
#ifdef STM32C5
    // Pin/AF mapping from the STM32C562 / C59x / C5A3 datasheet alternate function tables.
    // Note SPI3 is not uniformly AF6: PB1 and PA4 are AF4, PE2/PE5/PE6/PB0/PD6/PG8 are AF5,
    // and PB2/PB5/PB15 MOSI are AF7. Port G only exists on C59x / C5A3.
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5),  GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB3),  GPIO_AF5_SPI1 },
#ifdef TARGET_IO_PORTG
            { DEFIO_TAG_E(PG11), GPIO_AF5_SPI1 },
#endif
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6),  GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB4),  GPIO_AF5_SPI1 },
#ifdef TARGET_IO_PORTG
            { DEFIO_TAG_E(PG9),  GPIO_AF5_SPI1 },
#endif
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7),  GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB5),  GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB15), GPIO_AF6_SPI1 },
            { DEFIO_TAG_E(PD7),  GPIO_AF5_SPI1 },
        },
        .rcc = RCC_APB2(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PA5),  GPIO_AF6_SPI2 },
            { DEFIO_TAG_E(PA9),  GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PA12), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB2),  GPIO_AF6_SPI2 },
            { DEFIO_TAG_E(PB10), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB13), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PD3),  GPIO_AF5_SPI2 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA7),  GPIO_AF6_SPI2 },
            { DEFIO_TAG_E(PB14), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC2),  GPIO_AF5_SPI2 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA8),  GPIO_AF6_SPI2 },
            { DEFIO_TAG_E(PB15), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC1),  GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PC3),  GPIO_AF5_SPI2 },
#ifdef TARGET_IO_PORTG
            { DEFIO_TAG_E(PG1),  GPIO_AF7_SPI2 },
#endif
        },
        .rcc = RCC_APB1L(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB1),  GPIO_AF4_SPI3 },
            { DEFIO_TAG_E(PB3),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PB7),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PB9),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC10), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PE2),  GPIO_AF5_SPI3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB0),  GPIO_AF5_SPI3 },
            { DEFIO_TAG_E(PB4),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PB6),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC11), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PD7),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PE5),  GPIO_AF5_SPI3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA3),  GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PA4),  GPIO_AF4_SPI3 },
            { DEFIO_TAG_E(PB2),  GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PB5),  GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PB15), GPIO_AF7_SPI3 },
            { DEFIO_TAG_E(PC12), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PD6),  GPIO_AF5_SPI3 },
            { DEFIO_TAG_E(PE6),  GPIO_AF5_SPI3 },
#ifdef TARGET_IO_PORTG
            { DEFIO_TAG_E(PG8),  GPIO_AF5_SPI3 },
#endif
        },
        .rcc = RCC_APB1L(SPI3),
    },
#endif
#ifdef STM32G4
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB3), GPIO_AF5_SPI1 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB4), GPIO_AF5_SPI1 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB5), GPIO_AF5_SPI1 },
        },
        .rcc = RCC_APB2(SPI1),
        //.dmaIrqHandler = DMA2_ST3_HANDLER,
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PB13), GPIO_AF5_SPI2 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA10), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB14), GPIO_AF5_SPI2 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA11), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB15), GPIO_AF5_SPI2 },
        },
        .rcc = RCC_APB11(SPI2),
        //.dmaIrqHandler = DMA1_ST4_HANDLER,
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC10), GPIO_AF6_SPI3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC11), GPIO_AF6_SPI3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB5), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC12), GPIO_AF6_SPI3 },
        },
        .rcc = RCC_APB11(SPI3),
        //.dmaIrqHandler = DMA1_ST7_HANDLER,
    },
#endif
#ifdef AT32F4
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5),   GPIO_MUX_5},
            { DEFIO_TAG_E(PB3),   GPIO_MUX_5},
            { DEFIO_TAG_E(PE13),  GPIO_MUX_4},
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6),   GPIO_MUX_5},
            { DEFIO_TAG_E(PB4),   GPIO_MUX_5},
            { DEFIO_TAG_E(PE14),  GPIO_MUX_4}
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7),   GPIO_MUX_5},
            { DEFIO_TAG_E(PB5),   GPIO_MUX_5},
            { DEFIO_TAG_E(PE15),  GPIO_MUX_4},
        },
        .rcc = RCC_APB2(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
             { DEFIO_TAG_E(PB10), GPIO_MUX_5},
             { DEFIO_TAG_E(PB13), GPIO_MUX_5},
             { DEFIO_TAG_E(PC7),  GPIO_MUX_5},
             { DEFIO_TAG_E(PD1),  GPIO_MUX_6},

        },
        .misoPins = {
            { DEFIO_TAG_E(PA12),  GPIO_MUX_5},
            { DEFIO_TAG_E(PB14),  GPIO_MUX_5},
            { DEFIO_TAG_E(PC2),   GPIO_MUX_5},
            { DEFIO_TAG_E(PD3),   GPIO_MUX_6},
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15),  GPIO_MUX_5},
            { DEFIO_TAG_E(PC1),   GPIO_MUX_7},
            { DEFIO_TAG_E(PC3),   GPIO_MUX_5},
            { DEFIO_TAG_E(PD4),   GPIO_MUX_6},
        },
        .rcc = RCC_APB1(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3),  GPIO_MUX_6},
            { DEFIO_TAG_E(PB12), GPIO_MUX_7},
            { DEFIO_TAG_E(PC10), GPIO_MUX_6},
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4),  GPIO_MUX_6},
            { DEFIO_TAG_E(PC11), GPIO_MUX_6},
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB0),  GPIO_MUX_7},
            { DEFIO_TAG_E(PB2),  GPIO_MUX_7},
            { DEFIO_TAG_E(PB5),  GPIO_MUX_6},
            { DEFIO_TAG_E(PC12),  GPIO_MUX_6},
            { DEFIO_TAG_E(PD0),  GPIO_MUX_6},
        },
        .rcc = RCC_APB1(SPI3),
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PB7),  GPIO_MUX_6},
            { DEFIO_TAG_E(PB13), GPIO_MUX_6},
        },
        .misoPins = {
            { DEFIO_TAG_E(PA11),  GPIO_MUX_6},
            { DEFIO_TAG_E(PB8) ,  GPIO_MUX_6},
            { DEFIO_TAG_E(PD0) ,  GPIO_MUX_5},
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA1),   GPIO_MUX_5},
            { DEFIO_TAG_E(PB9),   GPIO_MUX_6},
        },
        .rcc = RCC_APB2(SPI4),
    },
#endif
#ifdef APM32F4
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB3), GPIO_AF5_SPI1 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB4), GPIO_AF5_SPI1 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5_SPI1 },
            { DEFIO_TAG_E(PB5), GPIO_AF5_SPI1 },
        },
        .rcc = RCC_APB2(SPI1),
        .dmaIrqHandler = DMA2_ST3_HANDLER,
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PB10), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB13), GPIO_AF5_SPI2 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PC2), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB14), GPIO_AF5_SPI2 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PC3), GPIO_AF5_SPI2 },
            { DEFIO_TAG_E(PB15), GPIO_AF5_SPI2 },
        },
        .rcc = RCC_APB1(SPI2),
        .dmaIrqHandler = DMA1_ST4_HANDLER,
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC10), GPIO_AF6_SPI3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC11), GPIO_AF6_SPI3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB5), GPIO_AF6_SPI3 },
            { DEFIO_TAG_E(PC12), GPIO_AF6_SPI3 },
        },
        .rcc = RCC_APB1(SPI3),
        .dmaIrqHandler = DMA1_ST7_HANDLER,
    },
#endif
#ifdef X32M7

    #ifdef USE_SPI_DEVICE_1
    [SPIDEV_1] = {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF4 },
            { DEFIO_TAG_E(PB3), GPIO_AF1 },
            { DEFIO_TAG_E(PG11), GPIO_AF6 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF4 },
            { DEFIO_TAG_E(PB4), GPIO_AF2 },
            { DEFIO_TAG_E(PG9), GPIO_AF5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5 },
            { DEFIO_TAG_E(PD7), GPIO_AF3 },
            { DEFIO_TAG_E(PB5), GPIO_AF5 },
        },
        .rcc = RCC_APB2_2(SPI1),
    },
    #endif
    #ifdef USE_SPI_DEVICE_2
    [SPIDEV_2] = {
            .device = SPIDEV_2,
            .reg = (spiResource_t *)SPI2,
            .sckPins = {
                { DEFIO_TAG_E(PA9), GPIO_AF3 },
                { DEFIO_TAG_E(PB10), GPIO_AF4 },
                { DEFIO_TAG_E(PB13), GPIO_AF4 },
                { DEFIO_TAG_E(PD3), GPIO_AF4 },
                { DEFIO_TAG_E(PI1), GPIO_AF6 },
            },
            .misoPins = {
                { DEFIO_TAG_E(PB14), GPIO_AF4 },
                { DEFIO_TAG_E(PC2), GPIO_AF6 },
                { DEFIO_TAG_E(PI2), GPIO_AF5 },
            },
            .mosiPins = {
                { DEFIO_TAG_E(PB15), GPIO_AF4 },
                { DEFIO_TAG_E(PC1), GPIO_AF4 },
                { DEFIO_TAG_E(PC3), GPIO_AF6 },
                { DEFIO_TAG_E(PI3), GPIO_AF5 },
            },
            .rcc = RCC_APB2_2(SPI2),
        },
    #endif
    #ifdef USE_SPI_DEVICE_3
    [SPIDEV_3] = {
            .device = SPIDEV_3,
            .reg = (spiResource_t *)SPI3,
            .sckPins = {
                { DEFIO_TAG_E(PB3), GPIO_AF2 },
                { DEFIO_TAG_E(PC10), GPIO_AF5 },
                { DEFIO_TAG_E(PD7), GPIO_AF4 },
            },
            .misoPins = {
                { DEFIO_TAG_E(PB1), GPIO_AF6 },
                { DEFIO_TAG_E(PB4), GPIO_AF4 },
                { DEFIO_TAG_E(PC11), GPIO_AF4 },
                { DEFIO_TAG_E(PD5), GPIO_AF4 },
            },
            .mosiPins = {
                { DEFIO_TAG_E(PB2), GPIO_AF6 },
                { DEFIO_TAG_E(PC12), GPIO_AF5 },
                { DEFIO_TAG_E(PD6), GPIO_AF5 },
                { DEFIO_TAG_E(PB5), GPIO_AF6 },
            },
            .rcc = RCC_APB1_2(SPI3),
        },
    #endif
    #ifdef USE_SPI_DEVICE_4
    [SPIDEV_4] = {
            .device = SPIDEV_4,
            .reg = (spiResource_t *)SPI4,
            .sckPins = {
                { DEFIO_TAG_E(PA5), GPIO_AF5 },
                { DEFIO_TAG_E(PB3), GPIO_AF3 },
                { DEFIO_TAG_E(PC12), GPIO_AF6 },
                { DEFIO_TAG_E(PG13), GPIO_AF5 },
            },
            .misoPins = {
                { DEFIO_TAG_E(PA6), GPIO_AF5 },
                { DEFIO_TAG_E(PB4), GPIO_AF5 },
                { DEFIO_TAG_E(PG12), GPIO_AF7 },
            },
            .mosiPins = {
                { DEFIO_TAG_E(PA7), GPIO_AF6 },
                { DEFIO_TAG_E(PB5), GPIO_AF7 },
                { DEFIO_TAG_E(PG14), GPIO_AF6 },
            },
            .rcc = RCC_APB5_1(SPI4),
        },
    #endif
    #ifdef USE_SPI_DEVICE_5
    [SPIDEV_5] = {
            .device = SPIDEV_5,
            .reg = (spiResource_t *)SPI5,
            .sckPins = {
                { DEFIO_TAG_E(PF7), GPIO_AF4 },
                { DEFIO_TAG_E(PH6), GPIO_AF5 },
            },
            .misoPins = {
                { DEFIO_TAG_E(PF8), GPIO_AF5 },
                { DEFIO_TAG_E(PH7), GPIO_AF4 },
                { DEFIO_TAG_E(PJ11), GPIO_AF3 },
            },
            .mosiPins = {
                { DEFIO_TAG_E(PF9), GPIO_AF5 },
                { DEFIO_TAG_E(PF11), GPIO_AF3 },
                { DEFIO_TAG_E(PJ10), GPIO_AF3 },
            },
            .rcc = RCC_APB5_1(SPI5),
        },
    #endif
    #ifdef USE_SPI_DEVICE_6
    [SPIDEV_6] = {
            .device = SPIDEV_6,
            .reg = (spiResource_t *)SPI6,
            .sckPins = {
                { DEFIO_TAG_E(PE2), GPIO_AF4 },
                { DEFIO_TAG_E(PE12), GPIO_AF5 },
                { DEFIO_TAG_E(PF3), GPIO_AF5 },
            },
            .misoPins = {
                { DEFIO_TAG_E(PE5), GPIO_AF4 },
                { DEFIO_TAG_E(PE13), GPIO_AF4 },
                { DEFIO_TAG_E(PF4), GPIO_AF6 },
            },
            .mosiPins = {
                { DEFIO_TAG_E(PE6), GPIO_AF3 },
                { DEFIO_TAG_E(PE14), GPIO_AF5 },
                { DEFIO_TAG_E(PF5), GPIO_AF5 },
            },
            .rcc = RCC_APB5_1(SPI6),
        },
    #endif
    #ifdef USE_SPI_DEVICE_7
    [SPIDEV_7] = {
            .device = SPIDEV_7,
            .reg = (spiResource_t *)SPI7,
            .sckPins = {
                { DEFIO_TAG_E(PI8), GPIO_AF3 },
                { DEFIO_TAG_E(PJ1), GPIO_AF4 },
            },
            .misoPins = {
                { DEFIO_TAG_E(PH14), GPIO_AF5 },
                { DEFIO_TAG_E(PI13), GPIO_AF4 },
                { DEFIO_TAG_E(PJ3), GPIO_AF3 },
            },
            .mosiPins = {
                { DEFIO_TAG_E(PH15), GPIO_AF5 },
                { DEFIO_TAG_E(PI14), GPIO_AF4 },
                { DEFIO_TAG_E(PJ4), GPIO_AF3 },
            },
            .rcc = RCC_APB5_1(SPI7),
        },
    #endif
#endif
#ifdef GD32F4
    {
        .device = SPIDEV_0,
        .reg = (spiResource_t *)SPI0,
        .sckPins = {
            { DEFIO_TAG_E(PA5) },
            { DEFIO_TAG_E(PB3) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6) },
            { DEFIO_TAG_E(PB4) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7) },
            { DEFIO_TAG_E(PB5) },
        },
        .af = GPIO_AF_5,
        .rcc = RCC_APB2(SPI0),
    },
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PB10) },
            { DEFIO_TAG_E(PB13) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB14) },
            { DEFIO_TAG_E(PC2) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15) },
            { DEFIO_TAG_E(PC3) },
        },
        .af = GPIO_AF_5,
        .rcc = RCC_APB1(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PB3) },
            { DEFIO_TAG_E(PC10) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4) },
            { DEFIO_TAG_E(PC11) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB5) },
            { DEFIO_TAG_E(PC12) },
        },
        .af = GPIO_AF_6,
        .rcc = RCC_APB1(SPI2),
    },
#endif
#ifdef GD32H7
    {
        .device = SPIDEV_0,
        .reg = (spiResource_t *)SPI0,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF_5 },
            { DEFIO_TAG_E(PB3), GPIO_AF_5 },
            { DEFIO_TAG_E(PG11), GPIO_AF_5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF_5 },
            { DEFIO_TAG_E(PB4), GPIO_AF_5 },
            { DEFIO_TAG_E(PG9), GPIO_AF_5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF_5 },
            { DEFIO_TAG_E(PB5), GPIO_AF_5 },
            { DEFIO_TAG_E(PD7), GPIO_AF_5 },
        },
        .rcc = RCC_APB2(SPI0),
    },
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PB13), GPIO_AF_5 },
            { DEFIO_TAG_E(PB10), GPIO_AF_5 },
            { DEFIO_TAG_E(PA9), GPIO_AF_5 },
            { DEFIO_TAG_E(PA14), GPIO_AF_5 },
            { DEFIO_TAG_E(PD3), GPIO_AF_5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB14), GPIO_AF_5 },
            { DEFIO_TAG_E(PG2), GPIO_AF_5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15), GPIO_AF_5 },
            { DEFIO_TAG_E(PC1), GPIO_AF_5 },
            { DEFIO_TAG_E(PG3), GPIO_AF_5 },
        },
        .rcc = RCC_APB1(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PB3) ,GPIO_AF_6},
            { DEFIO_TAG_E(PC10),GPIO_AF_6} ,
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4) ,GPIO_AF_6},
            { DEFIO_TAG_E(PC11) ,GPIO_AF_6},
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB5) ,GPIO_AF_7},
            { DEFIO_TAG_E(PC12) ,GPIO_AF_6},
             { DEFIO_TAG_E(PB2) ,GPIO_AF_7},
             { DEFIO_TAG_E(PD6) ,GPIO_AF_5},
        },
        .rcc = RCC_APB1(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PE12) , GPIO_AF_5 },
             { DEFIO_TAG_E(PE2) , GPIO_AF_5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PE13) , GPIO_AF_5 },
             { DEFIO_TAG_E(PE5) , GPIO_AF_5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PE14) , GPIO_AF_5 },
             { DEFIO_TAG_E(PE6) , GPIO_AF_5 },
        },
        .rcc = RCC_APB2(SPI3),
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PF7) , GPIO_AF_5 },

        },
        .misoPins = {
            { DEFIO_TAG_E(PF8) , GPIO_AF_5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PF9) , GPIO_AF_5 },
            { DEFIO_TAG_E(PF11) , GPIO_AF_5 },
        },
        .rcc = RCC_APB2(SPI4),
    },
    {
        .device = SPIDEV_5,
        .reg = (spiResource_t *)SPI5,
        .sckPins = {
            { DEFIO_TAG_E(PA5) , GPIO_AF_8 },
            { DEFIO_TAG_E(PB3) , GPIO_AF_8 },
            { DEFIO_TAG_E(PC12) , GPIO_AF_5 },
            { DEFIO_TAG_E(PG13) , GPIO_AF_5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6) , GPIO_AF_8 },
            { DEFIO_TAG_E(PB4) , GPIO_AF_8 },
            { DEFIO_TAG_E(PG12) , GPIO_AF_5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7) , GPIO_AF_8 },
            { DEFIO_TAG_E(PB5) , GPIO_AF_8 },
            { DEFIO_TAG_E(PG14) , GPIO_AF_5 },
        },
        .rcc = RCC_APB2(SPI5),
    },
#endif
#if defined(CH32H4)
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5), GPIO_AF5 },
            { DEFIO_TAG_E(PB3), GPIO_AF5 },
            { DEFIO_TAG_E(PF5), GPIO_AF5 },
            { DEFIO_TAG_E(PF7), GPIO_AF3 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6), GPIO_AF5 },
            { DEFIO_TAG_E(PB4), GPIO_AF5 },
            { DEFIO_TAG_E(PF3), GPIO_AF5 },
            { DEFIO_TAG_E(PF9), GPIO_AF3 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7), GPIO_AF5 },
            { DEFIO_TAG_E(PB5), GPIO_AF5 },
            { DEFIO_TAG_E(PD7), GPIO_AF5 },
            { DEFIO_TAG_E(PF8), GPIO_AF3 },
        },
        .rcc = RCC_HB2(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PD3), GPIO_AF5 },
            { DEFIO_TAG_E(PA12), GPIO_AF5 },
            { DEFIO_TAG_E(PA9), GPIO_AF5 },
            { DEFIO_TAG_E(PB10), GPIO_AF5 },
            { DEFIO_TAG_E(PB13), GPIO_AF5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PC2), GPIO_AF5 },
            { DEFIO_TAG_E(PB14), GPIO_AF5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PC3), GPIO_AF5 },
            { DEFIO_TAG_E(PC1), GPIO_AF5 },
            { DEFIO_TAG_E(PB15), GPIO_AF5 },
        },
        .rcc = RCC_HB1(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PC10), GPIO_AF6 },
            { DEFIO_TAG_E(PA14), GPIO_AF1 },
            { DEFIO_TAG_E(PB3), GPIO_AF6 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PC11), GPIO_AF6 },
            { DEFIO_TAG_E(PB4), GPIO_AF6 },
            { DEFIO_TAG_E(PC9), GPIO_AF5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PC12), GPIO_AF6 },
            { DEFIO_TAG_E(PB2), GPIO_AF7 },
            { DEFIO_TAG_E(PB5), GPIO_AF7 },
            { DEFIO_TAG_E(PD6), GPIO_AF5 },
            { DEFIO_TAG_E(PA13), GPIO_AF1 },
        },
        .rcc = RCC_HB1(SPI3),
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PE12), GPIO_AF5 },
            { DEFIO_TAG_E(PE2), GPIO_AF5 },
        },
        .misoPins = {
            { DEFIO_TAG_E(PE13), GPIO_AF5 },
            { DEFIO_TAG_E(PE5), GPIO_AF5 },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PE14), GPIO_AF5 },
            { DEFIO_TAG_E(PE6), GPIO_AF5 },
        },
        .rcc = RCC_HB1(SPI4),
    },
#endif
#if defined(UM324xF)
    {
        .device = SPIDEV_1,
        .reg = (spiResource_t *)SPI1,
        .sckPins = {
            { DEFIO_TAG_E(PA5) },
            { DEFIO_TAG_E(PB3) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PA6) },
            { DEFIO_TAG_E(PB4) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PA7) },
            { DEFIO_TAG_E(PB5) },
        },
        .af = GPIO_AF5_SPI1,
        .rcc = RCC_APB1(SPI1),
    },
    {
        .device = SPIDEV_2,
        .reg = (spiResource_t *)SPI2,
        .sckPins = {
            { DEFIO_TAG_E(PB10) },
            { DEFIO_TAG_E(PB13) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB14) },
            { DEFIO_TAG_E(PC2) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB15) },
            { DEFIO_TAG_E(PC3) },
        },
        .af = GPIO_AF5_SPI2,
        .rcc = RCC_APB2(SPI2),
    },
    {
        .device = SPIDEV_3,
        .reg = (spiResource_t *)SPI3,
        .sckPins = {
            { DEFIO_TAG_E(PB3) },
            { DEFIO_TAG_E(PC10) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PB4) },
            { DEFIO_TAG_E(PC11) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PB5) },
            { DEFIO_TAG_E(PC12) },
        },
        .af = GPIO_AF6_SPI3,
        .rcc = RCC_APB2(SPI3),
    },
    {
        .device = SPIDEV_4,
        .reg = (spiResource_t *)SPI4,
        .sckPins = {
            { DEFIO_TAG_E(PE3) },
        },
        .misoPins = {
            { DEFIO_TAG_E(PE5) },
        },
        .mosiPins = {
            { DEFIO_TAG_E(PE6) },
        },
        .af = GPIO_AF6_SPI4,
        .rcc = RCC_APB2(SPI4),
    },
#endif

};

void spiPinConfigure(const spiPinConfig_t *pConfig)
{
    for (size_t hwindex = 0 ; hwindex < ARRAYLEN(spiHardware) ; hwindex++) {
        const spiHardware_t *hw = &spiHardware[hwindex];

        if (!hw->reg) {
            continue;
        }

        const spiDevice_e device = hw->device;
        spiDevice_t *pDev = &spiDevice[device];

        for (int pindex = 0 ; pindex < MAX_SPI_PIN_SEL ; pindex++) {
            if (pConfig[device].ioTagSck == hw->sckPins[pindex].pin) {
                pDev->sck = hw->sckPins[pindex].pin;
#if SPI_TRAIT_AF_PIN
                pDev->sckAF = hw->sckPins[pindex].af;
#endif
            }
            if (pConfig[device].ioTagMiso == hw->misoPins[pindex].pin) {
                pDev->miso = hw->misoPins[pindex].pin;
#if SPI_TRAIT_AF_PIN
                pDev->misoAF = hw->misoPins[pindex].af;
#endif
            }
            if (pConfig[device].ioTagMosi == hw->mosiPins[pindex].pin) {
                pDev->mosi = hw->mosiPins[pindex].pin;
#if SPI_TRAIT_AF_PIN
                pDev->mosiAF = hw->mosiPins[pindex].af;
#endif
            }
        }

        if (pDev->sck && pDev->miso && pDev->mosi) {
            pDev->dev = hw->reg;
#if SPI_TRAIT_AF_PORT
            pDev->af = hw->af;
#endif
            pDev->rcc = hw->rcc;
            pDev->leadingEdge = false; // XXX Should be part of transfer context
#if defined(USE_DMA) && defined(USE_HAL_DRIVER)
            pDev->dmaIrqHandler = hw->dmaIrqHandler;
#endif
        }
    }
}
#endif
