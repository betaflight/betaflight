/*
 * This file is part of Cleanflight, Betaflight and INAV.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight, Betaflight and INAV are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#define MSP2_BETAFLIGHT_BIND                0x3000
#define MSP2_MOTOR_OUTPUT_REORDERING        0x3001
#define MSP2_SET_MOTOR_OUTPUT_REORDERING    0x3002
#define MSP2_SEND_DSHOT_COMMAND             0x3003
#define MSP2_GET_VTX_DEVICE_STATUS          0x3004
#define MSP2_GET_OSD_WARNINGS               0x3005  // returns active OSD warning message text
#define MSP2_GET_TEXT                       0x3006
#define MSP2_SET_TEXT                       0x3007
#define MSP2_GET_LED_STRIP_CONFIG_VALUES    0x3008
#define MSP2_SET_LED_STRIP_CONFIG_VALUES    0x3009
#define MSP2_SENSOR_CONFIG_ACTIVE           0x300A
#define MSP2_SENSOR_OPTICALFLOW             0x300B
#define MSP2_MCU_INFO                       0x300C
#define MSP2_GYRO_SENSOR_ACTIVE             0x300D
#define MSP2_BATTERY_PROFILE                0x300E
#define MSP2_SET_BATTERY_PROFILE            0x300F
#define MSP2_CLI_SETTING                    0x3010
#define MSP2_CLI_SETTING_INFO               0x3011
#define MSP2_CLI_COMMAND                    0x3012
// 0x3013 is MSP2_SENSOR_HX711 in betaflight/betaflight#15868
#define MSP2_GET_LED_STRIP_PROFILE_COUNT    0x3014  // returns LED_PROFILE_COUNT (uint8)
#define MSP2_GET_LED_STRIP_PROFILE_CONFIG   0x3015  // payload: profileIndex (uint8); response: profileIndex + profile blob
#define MSP2_SET_LED_STRIP_PROFILE_CONFIG   0x3016  // payload: profileIndex + profile blob; requires MSP_PORT_INBUF_SIZE >= LED_STRIP_PROFILE_MSP_SET_PAYLOAD_SIZE

// MSP2_CLI_COMMAND response flags (byte following the u16 total-length header)
#define MSP2_CLI_COMMAND_FLAG_TRUNCATED     (1 << 0) // output exceeded the pageable buffer
#define MSP2_CLI_COMMAND_FLAG_REFUSED       (1 << 1) // command refused or paging session mismatch

// MSP2_SET_TEXT and MSP2_GET_TEXT variable types
#define MSP2TEXT_PILOT_NAME                      1
#define MSP2TEXT_CRAFT_NAME                      2
#define MSP2TEXT_PID_PROFILE_NAME                3
#define MSP2TEXT_RATE_PROFILE_NAME               4
#define MSP2TEXT_BUILDKEY                        5
#define MSP2TEXT_RELEASENAME                     6
#define MSP2TEXT_CUSTOM_MSG_0                    7  // CUSTOM_MSG_MAX_NUM  entries are allocated
#define CUSTOM_MSG_MAX_NUM                       4
#define MSP2TEXT_BATTERY_PROFILE_NAME        11
#define MSP2TEXT_LED_STRIP_PROFILE_NAME      12
// next new variable type must be >= MSP2TEXT_LED_STRIP_PROFILE_NAME + 1 (13)
