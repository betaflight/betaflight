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

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
    #include "platform.h"

    #include "telemetry/mavlink_lib.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"

    #include "cli/settings_value.h"

    #include "telemetry/mavlink.h"
    #include "telemetry/mavlink_param.h"

    typedef struct paramTestConfig_s {
        uint8_t gcsSysid;
        uint16_t maxVelocity;
        int8_t maxAngle;
        int16_t hoverThrottle;
        uint8_t flags;
        int32_t minNavAltitude;
        uint8_t yawMode;
        uint32_t maxDistance;
        uint8_t orbitRadius[2];
        uint8_t posRate;
    } paramTestConfig_t;

    PG_DECLARE(paramTestConfig_t, paramTestConfig);
    PG_REGISTER(paramTestConfig_t, paramTestConfig, PG_RESERVED_FOR_TESTING_1, 0);
    PG_REGISTER(mavlinkGcsConfig_t, mavlinkGcsConfig, PG_MAVLINK_GCS_CONFIG, 0);

    static const char * const lookupYawMode[] = { "FIXED", NULL, "COURSE" };

    const lookupTableEntry_t lookupTables[] = {
        { lookupYawMode, ARRAYLEN(lookupYawMode) },
    };

    #define TEST_SETTING(settingName, settingType, field, ...) \
        { .name = settingName, .type = settingType, .config = { __VA_ARGS__ }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(paramTestConfig_t, field) }

    const clivalue_t valueTable[] = {
        TEST_SETTING("mavlink_gcs_sysid",         VAR_UINT8  | MODE_DIRECT | MASTER_VALUE, gcsSysid, .minmaxUnsigned = { 0, 255 }),
        TEST_SETTING("ap_max_velocity",           VAR_UINT16 | MODE_DIRECT | MASTER_VALUE, maxVelocity, .minmaxUnsigned = { 10, 2000 }),
        TEST_SETTING("ap_max_angle",              VAR_INT8   | MODE_DIRECT | MASTER_VALUE, maxAngle, .minmax = { -50, 50 }),
        TEST_SETTING("ap_hover_throttle",         VAR_INT16  | MODE_DIRECT | MASTER_VALUE, hoverThrottle, .minmax = { -2000, 2000 }),
        TEST_SETTING("ap_landing_altitude_m",     VAR_UINT8  | MODE_BITSET | MASTER_VALUE, flags, .bitpos = 1),
        TEST_SETTING("ap_min_nav_altitude_m",     VAR_INT32  | MODE_DIRECT | MASTER_VALUE, minNavAltitude, .d32Max = 1000),
        TEST_SETTING("ap_yaw_mode",               VAR_UINT8  | MODE_LOOKUP | MASTER_VALUE, yawMode, .lookup = { (lookupTableIndex_e)0 }),
        TEST_SETTING("ap_max_distance_from_home", VAR_UINT32 | MODE_DIRECT | MASTER_VALUE, maxDistance, .u32Max = 100000),
        TEST_SETTING("ap_hold_orbit_radius",      VAR_UINT8  | MODE_ARRAY  | MASTER_VALUE, orbitRadius, .array = { .length = 2 }),
        TEST_SETTING("mavlink_pos_rate",          VAR_UINT8  | MODE_DIRECT | MASTER_VALUE, posRate, .minmaxUnsigned = { 0, 50 }),
    };
    const uint16_t valueTableEntryCount = ARRAYLEN(valueTable);

    static int streamRateChanges;
    void mavlinkStreamRatesChanged(void) { streamRateChanges++; }
    static bool txHasRoom;
    bool mavlinkTxHasRoom(uint16_t) { return txHasRoom; }

    static std::vector<mavlink_message_t> *sentMessages = nullptr;
    void mavlinkSendMessage(mavlink_message_t *msg)
    {
        if (sentMessages) {
            sentMessages->push_back(*msg);
        }
    }
}

#include "gtest/gtest.h"

static const uint8_t GCS_SYS = 255;
static const uint8_t GCS_COMP = 190;
static const uint8_t FC_SYS = 1;
static const uint8_t FC_COMP = MAV_COMP_ID_AUTOPILOT1;

static const char * const builtInParams[] = {
    "GCS_SYSID", "AP_MAX_VEL", "AP_MAX_ANGLE", "AP_HOVER_THR", "AP_LAND_ALT", "AP_MIN_NAV_ALT", "AP_YAW_MODE", "AP_MAX_DIST", "SR_POS",
};

struct ParamValue {
    std::string name;
    mavlink_param_union_t value;
    uint16_t count;
    uint16_t index;
};

class MavlinkParamTest : public ::testing::Test {
protected:
    std::vector<mavlink_message_t> sent;

    void SetUp() override
    {
        paramTestConfig_t *cfg = paramTestConfigMutable();
        memset(cfg, 0, sizeof(*cfg));
        cfg->maxVelocity = 500;
        mavlinkGcsConfigMutable()->fcSysid = FC_SYS;
        streamRateChanges = 0;
        txHasRoom = true;
        sentMessages = &sent;
        mavParamInit();
    }

    void feed(mavlink_message_t msg)
    {
        msg.sysid = GCS_SYS;
        msg.compid = GCS_COMP;
        mavParamHandleMessage(&msg);
    }

    void requestList(uint8_t targetSystem = FC_SYS)
    {
        mavlink_message_t msg;
        mavlink_msg_param_request_list_pack(GCS_SYS, GCS_COMP, &msg, targetSystem, FC_COMP);
        feed(msg);
    }

    void read(const char *name, int16_t index)
    {
        mavlink_message_t msg;
        char id[16] = {};
        strncpy(id, name, sizeof(id));
        mavlink_msg_param_request_read_pack(GCS_SYS, GCS_COMP, &msg, FC_SYS, FC_COMP, id, index);
        feed(msg);
    }

    void setRaw(const char *name, float raw, uint8_t type)
    {
        mavlink_message_t msg;
        char id[16] = {};
        strncpy(id, name, sizeof(id));
        mavlink_msg_param_set_pack(GCS_SYS, GCS_COMP, &msg, FC_SYS, FC_COMP, id, raw, type);
        feed(msg);
    }

    void setUint16(const char *name, uint16_t value)
    {
        mavlink_param_union_t encoded = {};
        encoded.param_uint16 = value;
        setRaw(name, encoded.param_float, MAV_PARAM_TYPE_UINT16);
    }

    std::vector<ParamValue> values() const
    {
        std::vector<ParamValue> out;
        for (const auto &m : sent) {
            if (m.msgid != MAVLINK_MSG_ID_PARAM_VALUE) {
                continue;
            }
            mavlink_param_value_t v;
            mavlink_msg_param_value_decode(&m, &v);
            ParamValue pv;
            pv.name = std::string(v.param_id, strnlen(v.param_id, sizeof(v.param_id)));
            pv.value.param_float = v.param_value;
            pv.value.type = v.param_type;
            pv.count = v.param_count;
            pv.index = v.param_index;
            out.push_back(pv);
        }
        return out;
    }

    bool lastError(mavlink_param_error_t *error) const
    {
        for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
            if (it->msgid == MAVLINK_MSG_ID_PARAM_ERROR) {
                mavlink_msg_param_error_decode(&(*it), error);
                return true;
            }
        }
        return false;
    }

    void drainList()
    {
        while (mavParamSendNext()) {
        }
    }
};

TEST_F(MavlinkParamTest, ListSendsEachBuiltInSettingOnceInTableOrder)
{
    EXPECT_FALSE(mavParamSendNext());
    requestList();
    EXPECT_TRUE(sent.empty());
    drainList();

    const auto list = values();
    ASSERT_EQ(list.size(), ARRAYLEN(builtInParams));
    EXPECT_EQ(mavParamCount(), ARRAYLEN(builtInParams));
    for (size_t i = 0; i < list.size(); i++) {
        EXPECT_EQ(list[i].name, builtInParams[i]);
        EXPECT_EQ(list[i].index, i);
        EXPECT_EQ(list[i].count, ARRAYLEN(builtInParams));
    }
    EXPECT_FALSE(mavParamSendNext());
}

TEST_F(MavlinkParamTest, ANewListRequestStartsAgainFromTheFirstParam)
{
    requestList();
    mavParamSendNext();
    mavParamSendNext();
    requestList();
    sent.clear();
    ASSERT_TRUE(mavParamSendNext());
    const auto list = values();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_EQ(list[0].index, 0);
}

TEST_F(MavlinkParamTest, AReplyThatDoesNotFitIsDroppedAndTheListWaits)
{
    requestList();
    mavParamSendNext();
    txHasRoom = false;
    EXPECT_FALSE(mavParamSendNext());
    setUint16("AP_MAX_VEL", 1500);
    read("SR_POS", -1);
    setUint16("AP_MAX_VEL", 5);
    EXPECT_EQ(sent.size(), 1u);
    EXPECT_EQ(paramTestConfig()->maxVelocity, 1500);

    txHasRoom = true;
    sent.clear();
    ASSERT_TRUE(mavParamSendNext());
    const auto list = values();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_EQ(list[0].index, 1);
}

TEST_F(MavlinkParamTest, RequestsForAnotherSystemAreIgnored)
{
    requestList(7);
    EXPECT_FALSE(mavParamSendNext());
    EXPECT_TRUE(sent.empty());
}

TEST_F(MavlinkParamTest, RequestsFollowMavlinkSysid)
{
    mavlinkGcsConfigMutable()->fcSysid = 7;
    requestList(1);
    EXPECT_FALSE(mavParamSendNext());
    requestList(7);
    EXPECT_TRUE(mavParamSendNext());
}

TEST_F(MavlinkParamTest, ValuesAreEncodedBytewiseInTheirOwnType)
{
    paramTestConfig_t *cfg = paramTestConfigMutable();
    cfg->gcsSysid = 200;
    cfg->maxAngle = -20;
    cfg->hoverThrottle = -1500;
    cfg->flags = 0x02;
    cfg->minNavAltitude = -900;
    cfg->maxDistance = 100000;
    requestList();
    drainList();
    const auto list = values();
    ASSERT_EQ(list.size(), ARRAYLEN(builtInParams));

    EXPECT_EQ(list[0].value.type, MAV_PARAM_TYPE_UINT8);
    EXPECT_EQ(list[0].value.param_uint32, 200u);
    EXPECT_EQ(list[1].value.type, MAV_PARAM_TYPE_UINT16);
    EXPECT_EQ(list[1].value.param_uint32, 500u);
    EXPECT_EQ(list[2].value.type, MAV_PARAM_TYPE_INT8);
    EXPECT_EQ(list[2].value.param_int8, -20);
    EXPECT_EQ(list[3].value.type, MAV_PARAM_TYPE_INT16);
    EXPECT_EQ(list[3].value.param_int16, -1500);
    EXPECT_EQ(list[4].value.type, MAV_PARAM_TYPE_UINT8);
    EXPECT_EQ(list[4].value.param_uint32, 1u);
    EXPECT_EQ(list[5].value.type, MAV_PARAM_TYPE_INT32);
    EXPECT_EQ(list[5].value.param_int32, -900);
    EXPECT_EQ(list[7].value.type, MAV_PARAM_TYPE_UINT32);
    EXPECT_EQ(list[7].value.param_uint32, 100000u);
}

TEST_F(MavlinkParamTest, ReadByIndexOrByNameRepliesWithTheRealIndex)
{
    read("", 1);
    read("SR_POS", -1);
    const auto list = values();
    ASSERT_EQ(list.size(), 2u);
    EXPECT_EQ(list[0].name, "AP_MAX_VEL");
    EXPECT_EQ(list[0].index, 1);
    EXPECT_EQ(list[1].name, "SR_POS");
    EXPECT_EQ(list[1].index, 8);
}

TEST_F(MavlinkParamTest, ReadOfAMissingParamReportsThatItDoesNotExist)
{
    read("GCS_FS_TIMEOUT", -1);
    mavlink_param_error_t error;
    ASSERT_TRUE(lastError(&error));
    EXPECT_EQ(error.error, MAV_PARAM_ERROR_DOES_NOT_EXIST);
    EXPECT_EQ(error.target_system, GCS_SYS);
    EXPECT_EQ(error.target_component, GCS_COMP);
    EXPECT_EQ(std::string(error.param_id, strnlen(error.param_id, sizeof(error.param_id))), "GCS_FS_TIMEOUT");

    sent.clear();
    read("", 99);
    ASSERT_TRUE(lastError(&error));
    EXPECT_EQ(error.param_index, 99);
    EXPECT_TRUE(values().empty());
}

TEST_F(MavlinkParamTest, SetWritesTheSettingAndEchoesTheNewValue)
{
    setUint16("AP_MAX_VEL", 1500);
    EXPECT_EQ(paramTestConfig()->maxVelocity, 1500);
    mavlink_param_error_t error;
    EXPECT_FALSE(lastError(&error));
    const auto list = values();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_EQ(list[0].name, "AP_MAX_VEL");
    EXPECT_EQ(list[0].index, 1);
    EXPECT_EQ(list[0].value.param_uint32, 1500u);
}

TEST_F(MavlinkParamTest, SetOutOfRangeReportsItAndEchoesTheOldValue)
{
    setUint16("AP_MAX_VEL", 5);
    EXPECT_EQ(paramTestConfig()->maxVelocity, 500);
    ASSERT_EQ(sent.size(), 2u);
    EXPECT_EQ(sent[0].msgid, MAVLINK_MSG_ID_PARAM_ERROR);
    mavlink_param_error_t error;
    ASSERT_TRUE(lastError(&error));
    EXPECT_EQ(error.error, MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE);
    EXPECT_EQ(error.param_index, 1);
    const auto list = values();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_EQ(list[0].value.param_uint32, 500u);
}

TEST_F(MavlinkParamTest, SetRefusesAnEmptyLookupEntry)
{
    mavlink_param_union_t encoded = {};
    encoded.param_uint32 = 1;
    setRaw("AP_YAW_MODE", encoded.param_float, MAV_PARAM_TYPE_UINT8);
    mavlink_param_error_t error;
    ASSERT_TRUE(lastError(&error));
    EXPECT_EQ(error.error, MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE);
    EXPECT_EQ(paramTestConfig()->yawMode, 0);
}

TEST_F(MavlinkParamTest, SetOfAMissingParamReportsThatItDoesNotExist)
{
    setUint16("WP_ORBIT_RADIUS", 10);
    mavlink_param_error_t error;
    ASSERT_TRUE(lastError(&error));
    EXPECT_EQ(error.error, MAV_PARAM_ERROR_DOES_NOT_EXIST);
    EXPECT_TRUE(values().empty());
}

TEST_F(MavlinkParamTest, SetAsAFloatIsRoundedToTheSetting)
{
    setRaw("AP_MAX_VEL", 1499.6f, MAV_PARAM_TYPE_REAL32);
    EXPECT_EQ(paramTestConfig()->maxVelocity, 1500);
}

TEST_F(MavlinkParamTest, SetWithAnUnsupportedTypeReportsAMismatch)
{
    setRaw("AP_MAX_VEL", 1.0f, MAV_PARAM_TYPE_UINT64);
    mavlink_param_error_t error;
    ASSERT_TRUE(lastError(&error));
    EXPECT_EQ(error.error, MAV_PARAM_ERROR_TYPE_MISMATCH);
    EXPECT_EQ(paramTestConfig()->maxVelocity, 500);
    const auto list = values();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_EQ(list[0].value.param_uint32, 500u);
}

TEST_F(MavlinkParamTest, OnlyAStreamRateChangeReconfiguresTheStreams)
{
    mavlink_param_union_t encoded = {};
    encoded.param_uint32 = 10;
    setRaw("SR_POS", encoded.param_float, MAV_PARAM_TYPE_UINT8);
    EXPECT_EQ(paramTestConfig()->posRate, 10);
    EXPECT_EQ(streamRateChanges, 1);

    encoded.param_uint32 = 99;
    setRaw("SR_POS", encoded.param_float, MAV_PARAM_TYPE_UINT8);
    setUint16("AP_MAX_VEL", 1500);
    EXPECT_EQ(streamRateChanges, 1);
}
