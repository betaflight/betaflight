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

#include <stdint.h>

#include "platform.h"

#ifdef USE_DMA_SPEC

#include "timer_def.h"
#include "platform/adc_impl.h"
#include "drivers/bus_spi.h"
#include "drivers/dma_reqmap.h"
#include "platform/dma.h"

#include "pg/timerio.h"

typedef struct dmaPeripheralMapping_s {
    dmaPeripheral_e device;
    uint8_t index;
    dmaChannelSpec_t channelSpec[MAX_PERIPHERAL_DMA_OPTIONS];
} dmaPeripheralMapping_t;

typedef struct dmaTimerMapping_s {
    timerResource_t *tim;
    uint8_t channel;
    dmaChannelSpec_t channelSpec[MAX_TIMER_DMA_OPTIONS];
} dmaTimerMapping_t;


#define DMA(d, hs, c) { DMA_CODE(d, hs, c), (dmaResource_t *)DMA ## d ## _Stream ## c, DMA_Handshake_ ## hs }
#define NON_DMA   {{0}}

// The UM32 UART driver uses interrupts for both RX and TX.
static const dmaPeripheralMapping_t dmaPeripheralMapping[] = {
#ifdef USE_SPI
    { DMA_PERIPH_SPI_SDO,  SPIDEV_1,  { DMA(2, 5, 4), DMA(2, 3, 4) } },
    { DMA_PERIPH_SPI_SDI,  SPIDEV_1,  { DMA(2, 2, 5), DMA(2, 0, 5) } },
    { DMA_PERIPH_SPI_SDO,  SPIDEV_2,  { DMA(1, 4, 4) } },
    { DMA_PERIPH_SPI_SDI,  SPIDEV_2,  { DMA(1, 3, 5) } },
    // { DMA_PERIPH_SPI_SDO,  SPIDEV_3,  NON_DMA },
    // { DMA_PERIPH_SPI_SDI,  SPIDEV_3,  NON_DMA },
    { DMA_PERIPH_SPI_SDO,  SPIDEV_3,  { DMA(1, 5, 6), DMA(1, 7, 6) } },
    { DMA_PERIPH_SPI_SDI,  SPIDEV_3,  { DMA(1, 0, 7), DMA(1, 2, 7) } },
    { DMA_PERIPH_SPI_SDO,  SPIDEV_4,  { DMA(2, 9, 6) } },
    { DMA_PERIPH_SPI_SDI,  SPIDEV_4,  { DMA(2, 8, 7) } },
#endif // USE_SPI
#ifdef USE_ADC
    { DMA_PERIPH_ADC,     ADCDEV_1,  { DMA(2, 0, 3), DMA(2, 4, 3) } },
    { DMA_PERIPH_ADC,     ADCDEV_2,  { DMA(2, 2, 3), DMA(2, 3, 3) } },
#endif
};

#define TC(chan) DEF_TIM_CHANNEL(CH_ ## chan)

static const dmaTimerMapping_t dmaTimerMapping[] = {
    // Regenerated from the DEF_TIM_DMA__BTCH_* table in 'timer_def.h'
    // (D(DMAx, handshake, Stream) -> DMA(dma, hs, stream)). Keep both tables
    // in sync: timer_def.h feeds timerHardware, this feeds dmaGet*ByTimer.

    { (timerResource_t *)TIM1, TC(CH1), { DMA(2, 1, 2) } },  //BIT_BANG PACER
    { (timerResource_t *)TIM1, TC(CH2), { DMA(2, 6, 1), DMA(2, 6, 2) } },
    { (timerResource_t *)TIM1, TC(CH3), { DMA(2, 6, 1) } },
    { (timerResource_t *)TIM1, TC(CH4), { DMA(2, 4, 1) } },

    { (timerResource_t *)TIM2, TC(CH2), { DMA(1, 6, 1) } },
    { (timerResource_t *)TIM2, TC(CH3), { DMA(1, 1, 0) } }, //BIT_BANG PACER
    { (timerResource_t *)TIM2, TC(CH4), { DMA(1, 6, 1) } },

    { (timerResource_t *)TIM3, TC(CH1), { DMA(1, 4, 2), DMA(1, 4, 1) } },
    { (timerResource_t *)TIM3, TC(CH2), { DMA(1, 5, 1) } },
    { (timerResource_t *)TIM3, TC(CH3), { DMA(1, 7, 1) } },
    { (timerResource_t *)TIM3, TC(CH4), { DMA(1, 2, 1) } },

    { (timerResource_t *)TIM4, TC(CH1), { DMA(1, 0, 3) } },
    { (timerResource_t *)TIM4, TC(CH2), { DMA(1, 3, 2) } },
    { (timerResource_t *)TIM4, TC(CH3), { DMA(1, 7, 2) } },
    { (timerResource_t *)TIM4, TC(CH4), { DMA(1, 8, 1) } },

    { (timerResource_t *)TIM5, TC(CH1), { DMA(1, 2, 1) } },
    { (timerResource_t *)TIM5, TC(CH2), { DMA(1, 4, 2) } },
    { (timerResource_t *)TIM5, TC(CH3), { DMA(1, 0, 3) } },
    { (timerResource_t *)TIM5, TC(CH4), { DMA(1, 1, 1) } },

    { (timerResource_t *)TIM8, TC(CH1), { DMA(2, 2, 1) } },
    { (timerResource_t *)TIM8, TC(CH2), { DMA(2, 2, 1) } },
    { (timerResource_t *)TIM8, TC(CH3), { DMA(2, 2, 1) } },
    { (timerResource_t *)TIM8, TC(CH4), { DMA(2, 7, 0) } },  //BIT_BANG PACER

    { (timerResource_t *)TIM9, TC(CH1), { DMA(2, 10, 1), DMA(2, 10, 2) } },
    { (timerResource_t *)TIM9, TC(CH2), { DMA(2, 11, 1), DMA(2, 11, 2) } },
    { (timerResource_t *)TIM9, TC(CH3), { DMA(2, 12, 1), DMA(2, 12, 2) } },
    { (timerResource_t *)TIM9, TC(CH4), { DMA(2, 13, 1), DMA(2, 13, 2) } },

    { (timerResource_t *)TIM10, TC(CH1), { DMA(2, 11, 1) } },
    { (timerResource_t *)TIM10, TC(CH2), { DMA(2, 12, 1) } },
    { (timerResource_t *)TIM10, TC(CH3), { DMA(2, 13, 1) } },
    { (timerResource_t *)TIM10, TC(CH4), { DMA(2, 8, 1) } },

    { (timerResource_t *)TIM11, TC(CH1), { DMA(2, 12, 1) } },
    { (timerResource_t *)TIM11, TC(CH2), { DMA(2, 13, 1) } },

    { (timerResource_t *)TIM12, TC(CH1), { DMA(1, 13, 3) } },
    { (timerResource_t *)TIM12, TC(CH2), { DMA(1, 8, 1) } },
    { (timerResource_t *)TIM12, TC(CH3), { DMA(1, 9, 2) } },
    { (timerResource_t *)TIM12, TC(CH4), { DMA(1, 10, 3) } },

    { (timerResource_t *)TIM13, TC(CH1), { DMA(1, 8, 1) } },
    { (timerResource_t *)TIM13, TC(CH2), { DMA(1, 9, 2) } },
    { (timerResource_t *)TIM13, TC(CH3), { DMA(1, 10, 3) } },
    { (timerResource_t *)TIM13, TC(CH4), { DMA(1, 11, 3) } },

    { (timerResource_t *)TIM14, TC(CH1), { DMA(1, 9, 2) } },
    { (timerResource_t *)TIM14, TC(CH2), { DMA(1, 10, 3) } },
};

#undef TC
#undef DMA



const dmaChannelSpec_t *dmaGetChannelSpecByPeripheral(dmaPeripheral_e device, uint8_t index, int8_t opt)
{
    if (opt < 0 || opt >= MAX_PERIPHERAL_DMA_OPTIONS) {
        return NULL;
    }

    for (const dmaPeripheralMapping_t *periph =  dmaPeripheralMapping; periph < ARRAYEND(dmaPeripheralMapping) ; periph++) {

/*      tfp_printf("periph->device: %d, device: %d\n", periph->device, device);
        tfp_printf("periph->index: %d, index: %d\n", periph->index, index);
        tfp_printf("opt: %d\n", opt);
        tfp_printf("\r\n");
*/

        if (periph->device == device && periph->index == index && periph->channelSpec[opt].ref) {
            return &periph->channelSpec[opt];
        }
    }

    return NULL;
}

dmaoptValue_t dmaoptByTag(ioTag_t ioTag)
{
#ifdef USE_TIMER_MGMT
    for (unsigned i = 0; i < MAX_TIMER_PINMAP_COUNT; i++) {
        if (timerIOConfig(i)->ioTag == ioTag) {
            return timerIOConfig(i)->dmaopt;
        }
    }
#else
    UNUSED(ioTag);
#endif

    return DMA_OPT_UNUSED;
}

const dmaChannelSpec_t *dmaGetChannelSpecByTimerValue(timerResource_t *tim, uint8_t channel, dmaoptValue_t dmaopt)
{
    if (dmaopt < 0 || dmaopt >= MAX_TIMER_DMA_OPTIONS) {
        return NULL;
    }

    for (unsigned i = 0 ; i < ARRAYLEN(dmaTimerMapping) ; i++) {
        const dmaTimerMapping_t *timerMapping = &dmaTimerMapping[i];
        if (timerMapping->tim == tim && timerMapping->channel == channel && timerMapping->channelSpec[dmaopt].ref) {
            return &timerMapping->channelSpec[dmaopt];
        }
    }

    return NULL;
}

const dmaChannelSpec_t *dmaGetChannelSpecByTimer(const timerHardware_t *timer)
{
    if (!timer) {
        return NULL;
    }

    dmaoptValue_t dmaopt = dmaoptByTag(timer->tag);
    if(dmaopt == DMA_OPT_UNUSED){
        return NULL;
    }

    return dmaGetChannelSpecByTimerValue(timer->tim, timer->channel, dmaopt);
}

// dmaGetOptionByTimer is called by pgResetFn_timerIOConfig to find out dmaopt for pre-configured timer.

dmaoptValue_t dmaGetOptionByTimer(const timerHardware_t *timer)
{
    for (unsigned i = 0 ; i < ARRAYLEN(dmaTimerMapping); i++) {
        const dmaTimerMapping_t *timerMapping = &dmaTimerMapping[i];
        if (timerMapping->tim == timer->tim && timerMapping->channel == timer->channel) {
            for (unsigned j = 0; j < MAX_TIMER_DMA_OPTIONS; j++) {
                const dmaChannelSpec_t *dma = &timerMapping->channelSpec[j];
                if (dma->ref == timer->dmaRefConfigured
                    && dma->channel == timer->dmaChannelConfigured
                    ) {
                    return j;
                }
            }
        }
    }
    return DMA_OPT_UNUSED;
}

#endif // USE_DMA_SPEC
