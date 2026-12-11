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

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_TELEMETRY

#include "common/utils.h"
#include "common/unit.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"

#include "drivers/timer.h"
#include "drivers/serial.h"
#include "drivers/serial_softserial.h"

#include "io/serial.h"
#include "io/serial_feature_map.h"

#include "config/config.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "msp/msp_serial.h"

#include "rx/rx.h"

#include "telemetry/telemetry.h"
#include "telemetry/frsky_hub.h"
#include "telemetry/hott.h"
#include "telemetry/smartport.h"
#include "telemetry/ltm.h"
#include "telemetry/jetiexbus.h"
#include "telemetry/mavlink.h"
#include "telemetry/crsf.h"
#include "telemetry/ghst.h"
#include "telemetry/srxl.h"
#include "telemetry/ibus.h"
#include "telemetry/msp_shared.h"

PG_REGISTER_WITH_RESET_FN(telemetryConfig_t, telemetryConfig, PG_TELEMETRY_CONFIG, 7);

void pgResetFn_telemetryConfig(telemetryConfig_t *telemetryConfig)
{
    telemetryConfig->telemetry_inverted = false;
    telemetryConfig->halfDuplex = 1;
    telemetryConfig->gpsNoFixLatitude = 0;
    telemetryConfig->gpsNoFixLongitude = 0;
    telemetryConfig->frsky_coordinate_format = FRSKY_FORMAT_DMS;
    telemetryConfig->frsky_unit = UNIT_METRIC;
    telemetryConfig->frsky_vfas_precision = 0;
    telemetryConfig->hottAlarmSoundInterval = 5;
    telemetryConfig->pidValuesAsTelemetry = 0;
    telemetryConfig->report_cell_voltage = false;
    telemetryConfig->flysky_sensors[0] = IBUS_SENSOR_TYPE_TEMPERATURE;
    telemetryConfig->flysky_sensors[1] = IBUS_SENSOR_TYPE_RPM_FLYSKY;
    telemetryConfig->flysky_sensors[2] = IBUS_SENSOR_TYPE_EXTERNAL_VOLTAGE;
    telemetryConfig->disabledSensors = ESC_SENSOR_ALL | SENSOR_CAP_USED;
    telemetryConfig->mavlink_mah_as_heading_divisor = 0;
    telemetryConfig->mavlink_min_txbuff = 35;
    telemetryConfig->mavlink_extended_status_rate = 1;
    telemetryConfig->mavlink_rc_channels_rate = 1;
    telemetryConfig->mavlink_position_rate = 1;
    telemetryConfig->mavlink_extra1_rate = 2;
    telemetryConfig->mavlink_extra2_rate = 1;
    telemetryConfig->mavlink_extra3_rate = 1;
    telemetryConfig->crsf_tlm_accgyro = 0;
    telemetryConfig->mavlink_sysid = 1;
#ifdef USE_TELEMETRY_PROVIDERS
    for (unsigned i = 0; i < MAX_TELEMETRY_PROVIDERS; i++) {
        telemetryConfig->providers[i].protocol = TELEMETRY_PROTOCOL_NONE;
        telemetryConfig->providers[i].uart = SERIAL_PORT_NONE;
        telemetryConfig->providers[i].baud = BAUD_AUTO;
    }
#endif
#if defined(SBUS_TELEMETRY_UART) && defined(USE_TELEMETRY_SMARTPORT)
    telemetryConfig->providers[0].protocol = TELEMETRY_PROTOCOL_SMARTPORT;
    telemetryConfig->providers[0].uart = SBUS_TELEMETRY_UART;
#endif
}

void telemetryValidateProviders(void)
{
#ifdef USE_TELEMETRY_PROVIDERS
    // A protocol resolves to one port, so a later slot repeating it would never
    // run.  Drop it rather than leave config that silently does nothing.  Only
    // an earlier slot that owns a port wins, matching telemetryProviderPort().
    for (unsigned i = 1; i < MAX_TELEMETRY_PROVIDERS; i++) {
        const uint8_t protocol = telemetryConfig()->providers[i].protocol;
        if (protocol == TELEMETRY_PROTOCOL_NONE) {
            continue;
        }

        for (unsigned j = 0; j < i; j++) {
            if (telemetryConfig()->providers[j].protocol == protocol
                && telemetryConfig()->providers[j].uart != SERIAL_PORT_NONE) {
                telemetryConfigMutable()->providers[i].protocol = TELEMETRY_PROTOCOL_NONE;
                telemetryConfigMutable()->providers[i].uart = SERIAL_PORT_NONE;
                telemetryConfigMutable()->providers[i].baud = BAUD_AUTO;
                break;
            }
        }
    }
#endif
}

serialPortIdentifier_e telemetryProviderPort(uint8_t protocol)
{
#ifdef USE_TELEMETRY_PROVIDERS
    for (unsigned i = 0; i < MAX_TELEMETRY_PROVIDERS; i++) {
        const telemetryProvider_t *provider = &telemetryConfig()->providers[i];
        if (provider->protocol == protocol && provider->uart != SERIAL_PORT_NONE) {
            return provider->uart;
        }
    }
#else
    UNUSED(protocol);
#endif

    return SERIAL_PORT_NONE;
}

uint8_t telemetryProviderBaud(uint8_t protocol, serialPortIdentifier_e identifier)
{
    if (identifier == SERIAL_PORT_NONE) {
        return BAUD_AUTO;
    }

#ifdef USE_TELEMETRY_PROVIDERS
    for (unsigned i = 0; i < MAX_TELEMETRY_PROVIDERS; i++) {
        const telemetryProvider_t *provider = &telemetryConfig()->providers[i];
        if (provider->protocol == protocol && provider->uart == identifier) {
            return provider->baud;
        }
    }
#else
    UNUSED(protocol);
#endif

    return BAUD_AUTO;
}

void telemetryInit(void)
{
#ifdef USE_TELEMETRY_FRSKY_HUB
    initFrSkyHubTelemetry();
#endif
#ifdef USE_TELEMETRY_HOTT
    initHoTTTelemetry();
#endif
#ifdef USE_TELEMETRY_SMARTPORT
    initSmartPortTelemetry();
#endif
#ifdef USE_TELEMETRY_LTM
    initLtmTelemetry();
#endif
#ifdef USE_TELEMETRY_JETIEXBUS
    initJetiExBusTelemetry();
#endif
#ifdef USE_TELEMETRY_MAVLINK
    initMAVLinkTelemetry();
#endif
#ifdef USE_TELEMETRY_GHST
    initGhstTelemetry();
#endif
#ifdef USE_TELEMETRY_CRSF
    initCrsfTelemetry();
#if defined(USE_MSP_OVER_TELEMETRY)
    initCrsfMspBuffer();
#endif
#endif
#ifdef USE_TELEMETRY_SRXL
    initSrxlTelemetry();
#endif
#ifdef USE_TELEMETRY_IBUS
    initIbusTelemetry();
#endif
#if defined(USE_MSP_OVER_TELEMETRY)
    initSharedMsp();
#endif

    telemetryCheckState();
}

bool telemetryDetermineEnabledState(portSharing_e portSharing)
{
    bool enabled = portSharing == PORTSHARING_NOT_SHARED;

    if (portSharing == PORTSHARING_SHARED) {
        if (isModeActivationConditionPresent(BOXTELEMETRY))
            enabled = IS_RC_MODE_ACTIVE(BOXTELEMETRY);
        else
            enabled = ARMING_FLAG(ARMED);
    }

    return enabled;
}

bool telemetryCheckRxPortShared(serialPortIdentifier_e identifier, const SerialRXType serialrxProvider)
{
    const uint32_t functionMask = serialSynthesizeFunctionMask(identifier);

    if (functionMask & FUNCTION_RX_SERIAL && functionMask & TELEMETRY_SHAREABLE_PORT_FUNCTIONS_MASK &&
        (serialrxProvider == SERIALRX_SPEKTRUM1024 ||
        serialrxProvider == SERIALRX_SPEKTRUM2048 ||
        serialrxProvider == SERIALRX_SBUS ||
        serialrxProvider == SERIALRX_SUMD ||
        serialrxProvider == SERIALRX_SUMH ||
        serialrxProvider == SERIALRX_XBUS_MODE_B ||
        serialrxProvider == SERIALRX_XBUS_MODE_B_RJ01 ||
        serialrxProvider == SERIALRX_IBUS ||
        serialrxProvider == SERIALRX_MAVLINK)) {

        return true;
    }
#ifdef USE_TELEMETRY_IBUS
    if (functionMask & FUNCTION_TELEMETRY_IBUS
        && functionMask & FUNCTION_RX_SERIAL
        && serialrxProvider == SERIALRX_IBUS) {
        // IBUS serial RX & telemetry
        return true;
    }
#endif
#if defined(USE_MSP_OVER_TELEMETRY) && defined(USE_VTX_MSP)
    if (functionMask & FUNCTION_RX_SERIAL && functionMask & FUNCTION_VTX_MSP) {
        return true;
    }
#endif
    return false;
}

serialPort_t *telemetrySharedPort = NULL;

void telemetryCheckState(void)
{
#ifdef USE_TELEMETRY_FRSKY_HUB
    checkFrSkyHubTelemetryState();
#endif
#ifdef USE_TELEMETRY_HOTT
    checkHoTTTelemetryState();
#endif
#ifdef USE_TELEMETRY_SMARTPORT
    checkSmartPortTelemetryState();
#endif
#ifdef USE_TELEMETRY_LTM
    checkLtmTelemetryState();
#endif
#ifdef USE_TELEMETRY_JETIEXBUS
    checkJetiExBusTelemetryState();
#endif
#ifdef USE_TELEMETRY_MAVLINK
    checkMAVLinkTelemetryState();
#endif
#ifdef USE_TELEMETRY_CRSF
    checkCrsfTelemetryState();
#endif
#ifdef USE_TELEMETRY_GHST
    checkGhstTelemetryState();
#endif
#ifdef USE_TELEMETRY_SRXL
    checkSrxlTelemetryState();
#endif
#ifdef USE_TELEMETRY_IBUS
    checkIbusTelemetryState();
#endif
}

void telemetryProcess(uint32_t currentTime)
{
#ifdef USE_TELEMETRY_FRSKY_HUB
    handleFrSkyHubTelemetry(currentTime);
#else
    UNUSED(currentTime);
#endif
#ifdef USE_TELEMETRY_HOTT
    handleHoTTTelemetry(currentTime);
#else
    UNUSED(currentTime);
#endif
#ifdef USE_TELEMETRY_SMARTPORT
    handleSmartPortTelemetry();
#endif
#ifdef USE_TELEMETRY_LTM
    handleLtmTelemetry();
#endif
#ifdef USE_TELEMETRY_JETIEXBUS
    handleJetiExBusTelemetry();
#endif
#ifdef USE_TELEMETRY_MAVLINK
    handleMAVLinkTelemetry();
#endif
#ifdef USE_TELEMETRY_CRSF
    handleCrsfTelemetry(currentTime);
#endif
#ifdef USE_TELEMETRY_GHST
    handleGhstTelemetry(currentTime);
#endif
#ifdef USE_TELEMETRY_SRXL
    handleSrxlTelemetry(currentTime);
#endif
#ifdef USE_TELEMETRY_IBUS
    handleIbusTelemetry();
#endif
}

bool telemetryIsSensorEnabled(sensor_e sensor)
{
    return ~(telemetryConfig()->disabledSensors) & sensor;
}
#endif
