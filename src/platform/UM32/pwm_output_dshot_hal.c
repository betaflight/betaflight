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

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#ifdef USE_DSHOT

#include "build/debug.h"

#include "common/time.h"

#include "drivers/dma.h"
#include "drivers/dma_reqmap.h"
#include "platform/dma.h"
#include "drivers/dshot.h"
#include "dshot_dpwm.h"
#include "drivers/dshot_command.h"
#include "drivers/io.h"
#include "platform/io_impl.h"
#include "drivers/nvic.h"
#include "drivers/motor.h"
#include "drivers/pwm_output.h"
#include "pwm_output_dshot_shared.h"
#include "platform/rcc.h"
#include "drivers/time.h"
#include "drivers/timer.h"
#include "platform/timer.h"
#include "drivers/system.h"

// DMA handshake of each motor, from the DMA spec of the selected dmaopt.
// Do not use timerHardware->dmaChannelConfigured. It holds the handshake of
// the dmaopt in the timer table, and the user can select a different dmaopt.
static FAST_DATA_ZERO_INIT uint8_t dmaMotorHandshake[MAX_SUPPORTED_MOTORS];

#ifdef USE_DSHOT_TELEMETRY

void dshotEnableChannels(unsigned motorCount)
{
    for (unsigned i = 0; i < motorCount; i++) {
        if (dmaMotors[i].output & TIMER_OUTPUT_N_CHANNEL) {
            LL_EX_TIM_CC_EnableNChannel((TIM_TypeDef *)dmaMotors[i].timerHardware->tim, dmaMotors[i].llChannel);
        } else {
            LL_TIM_CC_EnableChannel((TIM_TypeDef *)dmaMotors[i].timerHardware->tim, dmaMotors[i].llChannel);
        }
    }
}

#endif

void pwmDshotSetDirectionOutput(
    motorDmaOutput_t * const motor
#ifndef USE_DSHOT_TELEMETRY
    , LL_TIM_OC_InitTypeDef* pOcInit, LL_DMA_InitTypeDef* pDmaInit
#endif
)
{
#ifdef USE_DSHOT_TELEMETRY
    LL_TIM_OC_InitTypeDef* pOcInit = &motor->ocInitStruct;
    LL_DMA_InitTypeDef* pDmaInit = &motor->dmaInitStruct;
#endif

    const timerHardware_t * const timerHardware = motor->timerHardware;
    TIM_TypeDef *timer = (TIM_TypeDef *)timerHardware->tim;

    xLL_EX_DMA_DisableResource(motor->dmaRef);

#ifdef USE_DSHOT_TELEMETRY
    motor->isInput = false;
#endif
    LL_TIM_OC_DisablePreload(timer, motor->llChannel);
    LL_TIM_OC_Init(timer, motor->llChannel, pOcInit);
    LL_TIM_OC_EnablePreload(timer, motor->llChannel);

#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        motor->dmaInitStruct.Direction = LL_DMA_MEMORY_TO_PERIPH;
        motor->dmaInitStruct.SrcAddress = (uint32_t)motor->timer->dmaBurstBuffer;
        motor->dmaInitStruct.DstAddress = (uint32_t)&timer->DMAR;
        motor->dmaInitStruct.SrcInc = LL_DMA_SRCINC_INC;
        motor->dmaInitStruct.DstInc = LL_DMA_DSTINC_NOC;
        motor->dmaInitStruct.SrcPer = DMA_SRC_HANDSHAKING(DMA_Handshake_Rev);
        motor->dmaInitStruct.DstPer = DMA_DST_HANDSHAKING(timerHardware->dmaTimUPChannel);
    }else
#endif
    {
        motor->dmaInitStruct.Direction = LL_DMA_MEMORY_TO_PERIPH;
        motor->dmaInitStruct.SrcAddress = (uint32_t)motor->dmaBuffer;
        motor->dmaInitStruct.DstAddress = (uint32_t)timerChCCR(timerHardware);
        motor->dmaInitStruct.SrcInc = LL_DMA_SRCINC_INC;
        motor->dmaInitStruct.DstInc = LL_DMA_DSTINC_NOC;
        motor->dmaInitStruct.SrcPer = DMA_SRC_HANDSHAKING(DMA_Handshake_Rev);
        motor->dmaInitStruct.DstPer = DMA_DST_HANDSHAKING(dmaMotorHandshake[motor->index]);
    }

    xLL_EX_DMA_Init(motor->dmaRef, pDmaInit);
    xLL_EX_DMA_EnableIT_TC(motor->dmaRef);
}

#ifdef USE_DSHOT_TELEMETRY
FAST_CODE static void pwmDshotSetDirectionInput(
    motorDmaOutput_t * const motor
)
{
    LL_DMA_InitTypeDef* pDmaInit = &motor->dmaInitStruct;

    const timerHardware_t * const timerHardware = motor->timerHardware;
    TIM_TypeDef *timer = (TIM_TypeDef *)timerHardware->tim;

    xLL_EX_DMA_DisableResource(motor->dmaRef);

    motor->isInput = true;
    if (!inputStampUs) {
        inputStampUs = micros();
    }
    LL_TIM_EnableARRPreload(timer); // Only update the period once all channels are done
    timer->ARR = 0xffffffff;

    LL_TIM_IC_Init(timer, motor->llChannel, &motor->icInitStruct);

    motor->dmaInitStruct.Direction = LL_DMA_PERIPH_TO_MEMORY;
    motor->dmaInitStruct.SrcAddress = (uint32_t)timerChCCR(timerHardware);
    motor->dmaInitStruct.DstAddress = (uint32_t)motor->dmaBuffer;
    motor->dmaInitStruct.SrcInc = LL_DMA_SRCINC_NOC;
    motor->dmaInitStruct.DstInc = LL_DMA_DSTINC_INC;
    motor->dmaInitStruct.SrcPer = DMA_SRC_HANDSHAKING(dmaMotorHandshake[motor->index]);
    motor->dmaInitStruct.DstPer = DMA_DST_HANDSHAKING(DMA_Handshake_Rev);
    xLL_EX_DMA_Init(motor->dmaRef, pDmaInit);
}
#endif

FAST_CODE void pwmCompleteDshotMotorUpdate(void)
{
    /* If there is a dshot command loaded up, time it correctly with motor update*/
    if (!dshotCommandQueueEmpty() && !dshotCommandOutputIsEnabled(dshotMotorCount)) {
        return;
    }
    for (int i = 0; i < dmaMotorTimerCount; i++) {
#ifdef USE_DSHOT_DMAR
        if (useBurstDshot) {
            xLL_EX_DMA_SetSrcAddress(dmaMotorTimers[i].dmaBurstRef, (uint32_t)dmaMotorTimers[i].dmaBurstBuffer);
            xLL_EX_DMA_SetDataLength(dmaMotorTimers[i].dmaBurstRef, dmaMotorTimers[i].dmaBurstLength);
            xLL_EX_DMA_EnableResource(dmaMotorTimers[i].dmaBurstRef);

            /* configure the DMA Burst Mode */
            LL_TIM_ConfigDMABurst(dmaMotorTimers[i].timer, LL_TIM_DMABURST_BASEADDR_CCR1, TIM_DCR_DBL_2);
            /* Enable the TIM DMA Request */
            LL_TIM_EnableDMAReq_UPDATE(dmaMotorTimers[i].timer);
        } else
#endif
        {
            LL_TIM_DisableARRPreload(dmaMotorTimers[i].timer);
            ((TIM_TypeDef *)dmaMotorTimers[i].timer)->ARR = dmaMotorTimers[i].outputPeriod;

            /* Reset timer counter */
            LL_TIM_SetCounter(dmaMotorTimers[i].timer, 0);

            /* Enable channel DMA requests */
            LL_EX_TIM_EnableIT(dmaMotorTimers[i].timer, dmaMotorTimers[i].timerDmaSources);
            dmaMotorTimers[i].timerDmaSources = 0;
        }
    }

#ifdef USE_DSHOT_DMAR
    if (!useBurstDshot)
#endif
    {
        /* Non-burst DShot: re-arm each motor's own DMA channel. The UM324xF
           DW_ahb DMA does not auto-reload its source pointer, so every motor
           must be re-enabled here — pwmWriteDshotInt only sets the transfer
           length for UM324xF. */
        for (int i = 0; i < dshotMotorCount; i++) {
            motorDmaOutput_t *const motor = &dmaMotors[i];
            if (!motor->configured) {
                continue;
            }
            xLL_EX_DMA_SetSrcAddress(motor->dmaRef, (uint32_t)motor->dmaBuffer);
            xLL_EX_DMA_EnableResource(motor->dmaRef);
        }
    }
}

FAST_CODE static void motor_DMA_IRQHandler(dmaChannelDescriptor_t* descriptor)
{
    if (DMA_GET_FLAG_STATUS(descriptor, STATUSBLOCK)) {
        motorDmaOutput_t * const motor = &dmaMotors[descriptor->userParam];
#ifdef USE_DSHOT_TELEMETRY
        if (!motor->isInput) {
            dshotDMAHandlerCycleCounters.irqAt = getCycleCounter();
#endif
#ifdef USE_DSHOT_DMAR
            if (useBurstDshot) {
                LL_TIM_DisableDMAReq_UPDATE((TIM_TypeDef *)motor->timerHardware->tim);
                xLL_EX_DMA_DisableResource(motor->timerHardware->dmaTimUPRef);
            } else
#endif
            {
                LL_EX_TIM_DisableIT((TIM_TypeDef *)motor->timerHardware->tim, motor->timerDmaSource);
                xLL_EX_DMA_DisableResource(motor->dmaRef);
                xLL_EX_DMA_ConsumeRequest(motor->dmaRef);
            }

#ifdef USE_DSHOT_TELEMETRY
            if (useDshotTelemetry) {
                pwmDshotSetDirectionInput(motor);
                xLL_EX_DMA_SetDataLength(motor->dmaRef, GCR_TELEMETRY_INPUT_LEN);
                xLL_EX_DMA_EnableResource(motor->dmaRef);
                LL_EX_TIM_EnableIT((TIM_TypeDef *)motor->timerHardware->tim, motor->timerDmaSource);
                dshotDMAHandlerCycleCounters.changeDirectionCompletedAt = getCycleCounter();
            }
        }
#endif
        DMA_CLEAR_FLAG(descriptor, CLEARBLOCK);
    }
}

bool pwmDshotMotorHardwareConfig(const timerHardware_t *timerHardware, uint8_t motorIndex, uint8_t reorderedMotorIndex, motorProtocolTypes_e pwmProtocolType, uint8_t output)
{
#ifdef USE_DSHOT_TELEMETRY
#define OCINIT motor->ocInitStruct
#define DMAINIT motor->dmaInitStruct
#else
    LL_TIM_OC_InitTypeDef ocInitStruct;
    LL_DMA_InitTypeDef   dmaInitStruct;
#define OCINIT ocInitStruct
#define DMAINIT dmaInitStruct
#endif

    dmaResource_t *dmaRef = NULL;
    uint32_t dmaChannel = 0;

#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        dmaRef = timerHardware->dmaTimUPRef;
    } else
#endif
    {
        const dmaChannelSpec_t *dmaSpec = dmaGetChannelSpecByTimer(timerHardware);
        if (dmaSpec != NULL) {
            dmaRef = dmaSpec->ref;
            dmaChannel = DMA_CODE_CHANNEL(dmaSpec->code);
            dmaMotorHandshake[motorIndex] = dmaSpec->channel;
        }
    }

    if (dmaRef == NULL) {
        return false;
    }

    const dmaIdentifier_e dmaIdentifier = dmaGetIdentifier(dmaRef);
    if (dmaIdentifier == DMA_NONE) {
        return false;
    }

    bool dmaIsConfigured = false;
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        dmaChannel = DMA_DEVICE_INDEX(dmaIdentifier);
        const resourceOwner_t *owner = dmaGetOwner(dmaIdentifier);
        if (owner->owner == OWNER_TIMUP && owner->index == timerGetTIMNumber(timerHardware->tim)) {
            dmaIsConfigured = true;
        } else if (!dmaAllocate(dmaIdentifier, OWNER_TIMUP, timerGetTIMNumber(timerHardware->tim))) {
            return false;
        }
    } else
#endif
    {
        if (!dmaAllocate(dmaIdentifier, OWNER_MOTOR, RESOURCE_INDEX(reorderedMotorIndex))) {
            return false;
        }
    }

    motorDmaOutput_t * const motor = &dmaMotors[motorIndex];
    motor->dmaRef = dmaRef;

    TIM_TypeDef *timer = (TIM_TypeDef *)timerHardware->tim;

    const uint8_t timerIndex = getTimerIndex(timer);
    const bool configureTimer = (timerIndex == dmaMotorTimerCount - 1);

    motor->timer = &dmaMotorTimers[timerIndex];
    motor->index = motorIndex;

    const IO_t motorIO = IOGetByTag(timerHardware->tag);
    // uint8_t pupMode = (output & TIMER_OUTPUT_INVERTED) ? GPIO_PULLDOWN : GPIO_PULLUP;
#ifdef USE_DSHOT_TELEMETRY
    if (useDshotTelemetry) {
        output ^= TIMER_OUTPUT_INVERTED;
    }
#endif
    motor->timerHardware = timerHardware;

    // motor->iocfg = IO_CONFIG(GPIO_MODE_AF_PP, GPIO_SPEED_FREQ_LOW, pupMode);

#ifdef USE_DSHOT_TELEMETRY
    if (useDshotTelemetry) {
        motor->iocfg = IO_CONFIG(GPIO_MODE_AF_PP, GPIO_SPEED_FREQ_LOW, GPIO_PULLUP);
    }else{
        motor->iocfg = IO_CONFIG(GPIO_MODE_AF_PP, GPIO_SPEED_FREQ_LOW, GPIO_PULLDOWN);
    }
#endif

    IOConfigGPIOAF(motorIO, motor->iocfg, timerHardware->alternateFunction);

    if (configureTimer) {
        LL_TIM_InitTypeDef init;
        LL_TIM_StructInit(&init);

        RCC_ClockCmd(timerRCC(timerHardware->tim), ENABLE);
        LL_TIM_DisableCounter(timer);

        init.Prescaler = (uint16_t)(lrintf((float) timerClockFromInstance(timerHardware->tim) / getDshotHz(pwmProtocolType) + 0.01f) - 1);
        init.Autoreload = (pwmProtocolType == PWM_TYPE_PROSHOT1000 ? MOTOR_NIBBLE_LENGTH_PROSHOT : MOTOR_BITLENGTH) - 1;
        init.ClockDivision = LL_TIM_CLOCKDIVISION_DIV1;
        init.RepetitionCounter = 0;
        init.CounterMode = LL_TIM_COUNTERMODE_UP;
        LL_TIM_Init(timer, &init);
    }

    LL_TIM_OC_StructInit(&OCINIT);
    OCINIT.OCMode = LL_TIM_OCMODE_PWM1;
    if (output & TIMER_OUTPUT_N_CHANNEL) {
        OCINIT.OCNState = LL_TIM_OCSTATE_ENABLE;
        OCINIT.OCNIdleState = LL_TIM_OCIDLESTATE_LOW;
        OCINIT.OCNPolarity = (output & TIMER_OUTPUT_INVERTED) ? LL_TIM_OCPOLARITY_LOW : LL_TIM_OCPOLARITY_HIGH;
    } else {
        OCINIT.OCState = LL_TIM_OCSTATE_ENABLE;
        OCINIT.OCIdleState = LL_TIM_OCIDLESTATE_HIGH;
        OCINIT.OCPolarity =  (output & TIMER_OUTPUT_INVERTED) ? LL_TIM_OCPOLARITY_LOW : LL_TIM_OCPOLARITY_HIGH;
    }
    OCINIT.CompareValue = 0;

#ifdef USE_DSHOT_TELEMETRY
    LL_TIM_IC_StructInit(&motor->icInitStruct);
    motor->icInitStruct.ICPolarity = LL_TIM_IC_POLARITY_BOTHEDGE;
    motor->icInitStruct.ICPrescaler = LL_TIM_ICPSC_DIV1;
    motor->icInitStruct.ICFilter = 2;
#endif

    uint32_t channel = 0;
    switch (timerHardware->channel) {
    case TIM_CHANNEL_1: channel = LL_TIM_CHANNEL_CH1; break;
    case TIM_CHANNEL_2: channel = LL_TIM_CHANNEL_CH2; break;
    case TIM_CHANNEL_3: channel = LL_TIM_CHANNEL_CH3; break;
    case TIM_CHANNEL_4: channel = LL_TIM_CHANNEL_CH4; break;
    }
    motor->llChannel = channel;

#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        motor->timer->dmaBurstRef = dmaRef;
#ifdef USE_DSHOT_TELEMETRY
        motor->dmaRef = dmaRef;
#endif
    } else
#endif
    {
        motor->timerDmaSource = timerDmaSource(timerHardware->channel);
        motor->timer->timerDmaSources &= ~motor->timerDmaSource;
    }

    if (!dmaIsConfigured) {
        xLL_EX_DMA_DisableResource(dmaRef);
        xLL_EX_DMA_DeInit(dmaRef);

        dmaEnable(dmaIdentifier);
    }

    LL_DMA_StructInit(&DMAINIT);
    const uint32_t dshotBufferSize = (pwmProtocolType == MOTOR_PROTOCOL_PROSHOT1000 ? PROSHOT_DMA_BUFFER_SIZE : DSHOT_DMA_BUFFER_SIZE);
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        motor->timer->dmaBurstBuffer = &dshotBurstDmaBuffer[timerIndex][0];

        DMAINIT.Channel = dmaChannel;
        DMAINIT.SrcAddress = (uint32_t)motor->timer->dmaBurstBuffer;
        DMAINIT.DstAddress = (uint32_t)&timer->DMAR;
    } else
#endif
    {
        motor->dmaBuffer = &dshotDmaBuffer[motorIndex][0];

        DMAINIT.Channel = dmaChannel;
        DMAINIT.SrcAddress = (uint32_t)motor->dmaBuffer;
        DMAINIT.DstAddress = (uint32_t)(uint32_t)timerChCCR(timerHardware);
    }

    DMAINIT.Direction           = LL_DMA_MEMORY_TO_PERIPH;
    DMAINIT.DstMSize            = LL_DMA_BURST_DST_NUM_1;
    DMAINIT.SrcMSize            = LL_DMA_BURST_SRC_NUM_1;
    DMAINIT.SrcInc              = LL_DMA_SRCINC_INC;
    DMAINIT.DstInc              = LL_DMA_DSTINC_NOC;
    DMAINIT.SrcDataAlignment    = LL_DMA_SRCDATAALIGN_WORD;
    DMAINIT.DstDataAlignment    = LL_DMA_DSTDATAALIGN_WORD;
    DMAINIT.SrcHsSel            = LL_DMA_SRC_HS_HW;
    DMAINIT.DstHsSel            = LL_DMA_DST_HS_HW;
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        DMAINIT.SrcPer          = DMA_SRC_HANDSHAKING(DMA_Handshake_Rev);
        DMAINIT.DstPer          = DMA_DST_HANDSHAKING(timerHardware->dmaTimUPChannel);
        DMAINIT.NbData          = dshotBufferSize * 4;
    } else
#endif
    {
        DMAINIT.SrcPer          = DMA_SRC_HANDSHAKING(DMA_Handshake_Rev);
        DMAINIT.DstPer          = DMA_DST_HANDSHAKING(dmaMotorHandshake[motorIndex]);
        DMAINIT.NbData          = dshotBufferSize;
    }
    DMAINIT.SrcReload           = LL_DMA_SRC_RELOAD_DISABLE;
    DMAINIT.DstReload           = LL_DMA_DST_RELOAD_DISABLE;
    DMAINIT.FIFOMode            = LL_DMA_FIFOMODE_DISABLE;
    DMAINIT.FCMode              = LL_DMA_FCMODE_DISABLE;
    DMAINIT.Priority            = LL_DMA_PRIORITY_6;

    if (!dmaIsConfigured) {
        xLL_EX_DMA_Init(dmaRef, &DMAINIT);
        xLL_EX_DMA_EnableIT_TC(dmaRef);
    }

    motor->dmaRef = dmaRef;
    //PR#15500
    motor->timer->outputPeriod = (pwmProtocolType == PWM_TYPE_PROSHOT1000 ? (MOTOR_NIBBLE_LENGTH_PROSHOT) : MOTOR_BITLENGTH) - 1;

#ifdef USE_DSHOT_TELEMETRY
    motor->dshotTelemetryDeadtimeUs = DSHOT_TELEMETRY_DEADTIME_US + 1000000 *
        ( 16 * MOTOR_BITLENGTH) / getDshotHz(pwmProtocolType);
    pwmDshotSetDirectionOutput(motor);
#else
    pwmDshotSetDirectionOutput(motor, &OCINIT, &DMAINIT);
#endif

#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        if (!dmaIsConfigured) {
            dmaSetHandler(dmaIdentifier, motor_DMA_IRQHandler, NVIC_PRIO_DSHOT_DMA, motor->index);
        }
    } else
#endif
    {
        dmaSetHandler(dmaIdentifier, motor_DMA_IRQHandler, NVIC_PRIO_DSHOT_DMA, motor->index);
    }

    LL_TIM_OC_Init(timer, channel, &OCINIT);
    LL_TIM_OC_EnablePreload(timer, channel);
    LL_TIM_OC_DisableFast(timer, channel);

    LL_TIM_EnableCounter(timer);
    if (output & TIMER_OUTPUT_N_CHANNEL) {
        LL_EX_TIM_CC_EnableNChannel(timer, channel);
    } else {
        LL_TIM_CC_EnableChannel(timer, channel);
    }

    if (configureTimer) {
        LL_TIM_EnableAllOutputs(timer);
        LL_TIM_EnableARRPreload(timer);
        LL_TIM_EnableCounter(timer);
    }
#ifdef USE_DSHOT_TELEMETRY
    if (useDshotTelemetry) {
        // avoid high line during startup to prevent bootloader activation
        *timerChCCR(timerHardware) = 0xffff;
    }
#endif
    motor->configured = true;

    return true;
}
#endif
