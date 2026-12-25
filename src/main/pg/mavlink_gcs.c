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

#include "platform.h"

#ifdef USE_TELEMETRY_MAVLINK

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "pg/mavlink_gcs.h"

PG_REGISTER_WITH_RESET_TEMPLATE(mavlinkGcsConfig_t, mavlinkGcsConfig, PG_MAVLINK_GCS_CONFIG, 0);

PG_RESET_TEMPLATE(mavlinkGcsConfig_t, mavlinkGcsConfig,
    .sysid = 0,
    .failsafeTimeoutS = 5,
    .failsafeAction = MAVLINK_GCS_FS_ACTION_OFF,
    .fcSysid = 1,
);

#endif // USE_TELEMETRY_MAVLINK
