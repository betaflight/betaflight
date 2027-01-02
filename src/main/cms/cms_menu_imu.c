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

// Menu contents for PID, RATES, RC preview, misc
// Should be part of the relevant .c file.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <ctype.h>

#include "platform.h"

#ifdef USE_CMS

#include "build/version.h"
#include "build/build_config.h"

#include "cms/cms.h"
#include "cms/cms_types.h"
#include "cms/cms_menu_imu.h"

#include "common/utils.h"

#include "config/feature.h"
#include "config/simplified_tuning.h"

#include "config/config.h"
#include "config/config_psas.h"
#include "fc/controlrate_profile.h"
#include "fc/core.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"

#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/pid_init.h"
#include "flight/psas.h"

#include "pg/pg.h"

#include "sensors/battery.h"
#include "sensors/gyro.h"

#include "cli/settings.h"

//
// PID
//

#define PROFILE_INDEX_STRING_ADDITIONAL_SIZE 5 // Additional symbols for setProfileIndexString(): "2 (NAMENAME)\0"

static uint8_t tmpPidProfileIndex;
static uint8_t pidProfileIndex;
static char pidProfileIndexString[MAX_PROFILE_NAME_LENGTH + PROFILE_INDEX_STRING_ADDITIONAL_SIZE];

static uint8_t tempPid[3][3];
static uint16_t tempPidF[3];

static uint8_t tmpRateProfileIndex;
static uint8_t rateProfileIndex;
static char rateProfileIndexString[MAX_RATE_PROFILE_NAME_LENGTH + PROFILE_INDEX_STRING_ADDITIONAL_SIZE];
static controlRateConfig_t rateProfile;

#if ENABLE_PSAS
static uint8_t tmpPsasProfileIndex;
static uint8_t psasProfileIndex;
static char psasProfileIndexString[MAX_PSAS_PROFILE_NAME_LENGTH + PROFILE_INDEX_STRING_ADDITIONAL_SIZE];
#endif


static void setProfileIndexString(char *profileString, int profileIndex, const char *profileName)
{
    int charIndex = 0;
    profileString[charIndex++] = '1' + profileIndex;

#ifdef USE_PROFILE_NAMES
    const int profileNameLen = strlen(profileName);

    if (profileNameLen > 0) {
        profileString[charIndex++] = ' ';
        profileString[charIndex++] = '(';
        for (int i = 0; i < profileNameLen; i++) {
            profileString[charIndex++] = toupper(profileName[i]);
        }
        profileString[charIndex++] = ')';
    }
#else
    UNUSED(profileName);
#endif

    profileString[charIndex] = '\0';
}

static char pidProfileNames[PID_PROFILE_COUNT][MAX_PROFILE_NAME_LENGTH + PROFILE_INDEX_STRING_ADDITIONAL_SIZE];
static const char *pidProfileNamePtrs[PID_PROFILE_COUNT];

static char rateProfileNames[CONTROL_RATE_PROFILE_COUNT][MAX_PROFILE_NAME_LENGTH + PROFILE_INDEX_STRING_ADDITIONAL_SIZE];
static const char *rateProfileNamePtrs[CONTROL_RATE_PROFILE_COUNT];

#if ENABLE_PSAS
static char psasProfileNames[PSAS_PROFILE_COUNT][MAX_PSAS_PROFILE_NAME_LENGTH + PROFILE_INDEX_STRING_ADDITIONAL_SIZE];
static const char *psasProfileNamePtrs[PSAS_PROFILE_COUNT];
#endif

static const void *cmsx_menuImu_onEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    for (int i = 0; i < PID_PROFILE_COUNT; i++) {
        setProfileIndexString(pidProfileNames[i], i, pidProfiles(i)->profileName);
        pidProfileNamePtrs[i] = pidProfileNames[i];
    }

    pidProfileIndex = getCurrentPidProfileIndex();
    tmpPidProfileIndex = pidProfileIndex;

    for (int i = 0; i < CONTROL_RATE_PROFILE_COUNT; i++) {
        setProfileIndexString(rateProfileNames[i], i, controlRateProfilesMutable(i)->profileName);
        rateProfileNamePtrs[i] = rateProfileNames[i];
    }

    rateProfileIndex = getCurrentControlRateProfileIndex();
    tmpRateProfileIndex = rateProfileIndex;

#if ENABLE_PSAS
    for (int i = 0; i < PSAS_PROFILE_COUNT; i++) {
        setProfileIndexString(psasProfileNames[i], i, psasProfiles(i)->profileName);
        psasProfileNamePtrs[i] = psasProfileNames[i];
    }

    psasProfileIndex = getCurrentPsasProfileIndex();
    tmpPsasProfileIndex = psasProfileIndex;
#endif

    return NULL;
}

static const void *cmsx_menuImu_onExit(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    if (!ARMING_FLAG(ARMED)) {
        changePidProfile(pidProfileIndex);
    }
    changeControlRateProfile(rateProfileIndex);
#if ENABLE_PSAS
    if (!ARMING_FLAG(ARMED)) {
        changePsasProfile(getCurrentPsasProfileIndex());
    }
#endif

    return NULL;
}

static const void *cmsx_profileIndexOnChange(displayPort_t *displayPort, const void *ptr)
{
    UNUSED(displayPort);
    UNUSED(ptr);

    pidProfileIndex = tmpPidProfileIndex;
    changePidProfile(pidProfileIndex);

    return NULL;
}

static const void *cmsx_rateProfileIndexOnChange(displayPort_t *displayPort, const void *ptr)
{
    UNUSED(displayPort);
    UNUSED(ptr);

    rateProfileIndex = tmpRateProfileIndex;
    changeControlRateProfile(rateProfileIndex);

    return NULL;
}

static const void *cmsx_PidRead(void)
{

    const pidProfile_t *pidProfile = pidProfiles(pidProfileIndex);
    for (uint8_t i = 0; i < 3; i++) {
        tempPid[i][0] = pidProfile->pid[i].P;
        tempPid[i][1] = pidProfile->pid[i].I;
        tempPid[i][2] = pidProfile->pid[i].D;
        tempPidF[i] = pidProfile->pid[i].F;
    }

    return NULL;
}

static const void *cmsx_PidOnEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    setProfileIndexString(pidProfileIndexString, pidProfileIndex, currentPidProfile->profileName);
    cmsx_PidRead();

    return NULL;
}

static const void *cmsx_PidWriteback(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    pidProfile_t *pidProfile = currentPidProfile;
    for (uint8_t i = 0; i < 3; i++) {
        pidProfile->pid[i].P = tempPid[i][0];
        pidProfile->pid[i].I = tempPid[i][1];
        pidProfile->pid[i].D = tempPid[i][2];
        pidProfile->pid[i].F = tempPidF[i];
    }
    pidInitConfig(currentPidProfile);

    return NULL;
}

static OSD_Entry cmsx_menuPidEntries[] =
{
    { "-- PID --", OME_Label, NULL, pidProfileIndexString},

    { "ROLL  P", OME_UINT8 | SLIDER_RP, NULL, &(OSD_UINT8_t){ &tempPid[PID_ROLL][0],  0, 200, 1 }},
    { "ROLL  I", OME_UINT8 | SLIDER_RP, NULL, &(OSD_UINT8_t){ &tempPid[PID_ROLL][1],  0, 200, 1 }},
    { "ROLL  D", OME_UINT8 | SLIDER_RP, NULL, &(OSD_UINT8_t){ &tempPid[PID_ROLL][2],  0, 200, 1 }},
    { "ROLL  F", OME_UINT16 | SLIDER_RP, NULL, &(OSD_UINT16_t){ &tempPidF[PID_ROLL],  0, F_GAIN_MAX, 1 }},

    { "PITCH P", OME_UINT8 | SLIDER_RP, NULL, &(OSD_UINT8_t){ &tempPid[PID_PITCH][0], 0, 200, 1 }},
    { "PITCH I", OME_UINT8 | SLIDER_RP, NULL, &(OSD_UINT8_t){ &tempPid[PID_PITCH][1], 0, 200, 1 }},
    { "PITCH D", OME_UINT8 | SLIDER_RP, NULL, &(OSD_UINT8_t){ &tempPid[PID_PITCH][2], 0, 200, 1 }},
    { "PITCH F", OME_UINT16 | SLIDER_RP, NULL, &(OSD_UINT16_t){ &tempPidF[PID_PITCH], 0, F_GAIN_MAX, 1 }},

    { "YAW   P", OME_UINT8 | SLIDER_RPY, NULL, &(OSD_UINT8_t){ &tempPid[PID_YAW][0],   0, 200, 1 }},
    { "YAW   I", OME_UINT8 | SLIDER_RPY, NULL, &(OSD_UINT8_t){ &tempPid[PID_YAW][1],   0, 200, 1 }},
    { "YAW   D", OME_UINT8 | SLIDER_RPY, NULL, &(OSD_UINT8_t){ &tempPid[PID_YAW][2],   0, 200, 1 }},
    { "YAW   F", OME_UINT16 | SLIDER_RPY, NULL, &(OSD_UINT16_t){ &tempPidF[PID_YAW],   0, F_GAIN_MAX, 1 }},

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuPid = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XPID",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_PidOnEnter,
    .onExit = cmsx_PidWriteback,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuPidEntries
};

#ifdef USE_SIMPLIFIED_TUNING
static uint8_t cmsx_simplified_pids_mode;
static uint8_t cmsx_simplified_master_multiplier;
static uint8_t cmsx_simplified_roll_pitch_ratio;
static uint8_t cmsx_simplified_i_gain;
static uint8_t cmsx_simplified_d_gain;
static uint8_t cmsx_simplified_pi_gain;
#ifdef USE_D_MAX
static uint8_t cmsx_simplified_d_max_gain;
#endif
static uint8_t cmsx_simplified_feedforward_gain;
static uint8_t cmsx_simplified_pitch_pi_gain;

static uint8_t cmsx_simplified_dterm_filter;
static uint8_t cmsx_simplified_dterm_filter_multiplier;
static uint8_t cmsx_simplified_gyro_filter;
static uint8_t cmsx_simplified_gyro_filter_multiplier;
static uint8_t cmsx_tpa_rate;
static uint16_t cmsx_tpa_breakpoint;
static int8_t cmsx_tpa_low_rate;
static uint16_t cmsx_tpa_low_breakpoint;
static uint8_t cmsx_tpa_low_always;
static uint8_t cmsx_landing_disarm_threshold;

static const void *cmsx_simplifiedTuningOnEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    const pidProfile_t *pidProfile = pidProfiles(pidProfileIndex);

    cmsx_simplified_pids_mode = pidProfile->simplified_pids_mode;
    cmsx_simplified_master_multiplier = pidProfile->simplified_master_multiplier;
    cmsx_simplified_roll_pitch_ratio = pidProfile->simplified_roll_pitch_ratio;
    cmsx_simplified_i_gain = pidProfile->simplified_i_gain;
    cmsx_simplified_d_gain = pidProfile->simplified_d_gain;
    cmsx_simplified_pi_gain = pidProfile->simplified_pi_gain;
#ifdef USE_D_MAX
    cmsx_simplified_d_max_gain = pidProfile->simplified_d_max_gain;
#endif
    cmsx_simplified_feedforward_gain = pidProfile->simplified_feedforward_gain;
    cmsx_simplified_pitch_pi_gain = pidProfile->simplified_pitch_pi_gain;

    cmsx_simplified_dterm_filter = pidProfile->simplified_dterm_filter;
    cmsx_simplified_dterm_filter_multiplier = pidProfile->simplified_dterm_filter_multiplier;
    cmsx_simplified_gyro_filter = gyroConfig()->simplified_gyro_filter;
    cmsx_simplified_gyro_filter_multiplier = gyroConfig()->simplified_gyro_filter_multiplier;

    return 0;
}

static const void *cmsx_simplifiedTuningOnExit(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    pidProfile_t *pidProfile = currentPidProfile;

    const bool anySettingChanged = pidProfile->simplified_pids_mode != cmsx_simplified_pids_mode
        || pidProfile->simplified_master_multiplier != cmsx_simplified_master_multiplier
        || pidProfile->simplified_roll_pitch_ratio != cmsx_simplified_roll_pitch_ratio
        || pidProfile->simplified_i_gain != cmsx_simplified_i_gain
        || pidProfile->simplified_d_gain != cmsx_simplified_d_gain
        || pidProfile->simplified_pi_gain != cmsx_simplified_pi_gain
#ifdef USE_D_MAX
        || pidProfile->simplified_d_max_gain != cmsx_simplified_d_max_gain
#endif
        || pidProfile->simplified_feedforward_gain != cmsx_simplified_feedforward_gain
        || pidProfile->simplified_pitch_pi_gain != cmsx_simplified_pitch_pi_gain
        || pidProfile->simplified_dterm_filter != cmsx_simplified_dterm_filter
        || pidProfile->simplified_dterm_filter_multiplier != cmsx_simplified_dterm_filter_multiplier
        || gyroConfigMutable()->simplified_gyro_filter != cmsx_simplified_gyro_filter
        || gyroConfigMutable()->simplified_gyro_filter_multiplier != cmsx_simplified_gyro_filter_multiplier;

    if (anySettingChanged) {
        pidProfile->simplified_pids_mode = cmsx_simplified_pids_mode;
        pidProfile->simplified_master_multiplier = cmsx_simplified_master_multiplier;
        pidProfile->simplified_roll_pitch_ratio = cmsx_simplified_roll_pitch_ratio;
        pidProfile->simplified_i_gain = cmsx_simplified_i_gain;
        pidProfile->simplified_d_gain = cmsx_simplified_d_gain;
        pidProfile->simplified_pi_gain = cmsx_simplified_pi_gain;
#ifdef USE_D_MAX
        pidProfile->simplified_d_max_gain = cmsx_simplified_d_max_gain;
#endif
        pidProfile->simplified_feedforward_gain = cmsx_simplified_feedforward_gain;
        pidProfile->simplified_pitch_pi_gain = cmsx_simplified_pitch_pi_gain;

        pidProfile->simplified_dterm_filter = cmsx_simplified_dterm_filter;
        pidProfile->simplified_dterm_filter_multiplier = cmsx_simplified_dterm_filter_multiplier;
        gyroConfigMutable()->simplified_gyro_filter = cmsx_simplified_gyro_filter;
        gyroConfigMutable()->simplified_gyro_filter_multiplier = cmsx_simplified_gyro_filter_multiplier;

        applySimplifiedTuning(currentPidProfile, gyroConfigMutable());
    }

    return 0;
}

static const OSD_Entry cmsx_menuSimplifiedTuningEntries[] =
{
    { "-- SIMPLIFIED PID --", OME_Label, NULL, NULL},
    { "PID TUNING",        OME_TAB,   NULL, &(OSD_TAB_t)   { &cmsx_simplified_pids_mode, PID_SIMPLIFIED_TUNING_MODE_COUNT - 1, lookupTableSimplifiedTuningPidsMode } },

    { "-- BASIC --",       OME_Label, NULL, NULL},
    { "D GAINS",           OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_d_gain,            SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },
    { "P&I GAINS",         OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_pi_gain,           SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },
    { "FF GAINS",          OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_feedforward_gain,  SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },

    { "-- EXPERT --",      OME_Label, NULL, NULL},
#ifdef USE_D_MAX
    { "D MAX",             OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_d_max_gain,       SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },
#endif
    { "I GAINS",           OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_i_gain,            SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },

    { "PITCH:ROLL D",      OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_roll_pitch_ratio,  SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },
    { "PITCH:ROLL P,I&FF", OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_pitch_pi_gain,     SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },
    { "MASTER MULT",       OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_master_multiplier, SIMPLIFIED_TUNING_PIDS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },

    { "-- SIMPLIFIED FILTER --", OME_Label, NULL, NULL},
    { "GYRO TUNING",       OME_TAB,   NULL, &(OSD_TAB_t)   { &cmsx_simplified_gyro_filter,  1, lookupTableOffOn } },
    { "GYRO MULT",         OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_gyro_filter_multiplier,  SIMPLIFIED_TUNING_FILTERS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },
    { "DTERM TUNING",      OME_TAB,   NULL, &(OSD_TAB_t)   { &cmsx_simplified_dterm_filter, 1, lookupTableOffOn } },
    { "DTERM MULT",        OME_FLOAT, NULL, &(OSD_FLOAT_t) { &cmsx_simplified_dterm_filter_multiplier, SIMPLIFIED_TUNING_FILTERS_MIN, SIMPLIFIED_TUNING_MAX, 5, 10 } },

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuSimplifiedTuning = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XSIMPLIFIED",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_simplifiedTuningOnEnter,
    .onExit = cmsx_simplifiedTuningOnExit,
    .entries = cmsx_menuSimplifiedTuningEntries,
};
#endif // USE_SIMPLIFIED_TUNING

//
// Rate & Expo
//

static const void *cmsx_RateProfileRead(void)
{
    memcpy(&rateProfile, controlRateProfiles(rateProfileIndex), sizeof(controlRateConfig_t));

    return NULL;
}

static const void *cmsx_RateProfileWriteback(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    memcpy(controlRateProfilesMutable(rateProfileIndex), &rateProfile, sizeof(controlRateConfig_t));

    return NULL;
}

static const void *cmsx_RateProfileOnEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    setProfileIndexString(rateProfileIndexString, rateProfileIndex, controlRateProfilesMutable(rateProfileIndex)->profileName);
    cmsx_RateProfileRead();

    return NULL;
}

static const OSD_Entry cmsx_menuRateProfileEntries[] =
{
    { "-- RATE --", OME_Label, NULL, rateProfileIndexString },

    { "RC R RATE",   OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rcRates[FD_ROLL],    1, CONTROL_RATE_CONFIG_RC_RATES_MAX, 1, 10 } },
    { "RC P RATE",   OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rcRates[FD_PITCH],    1, CONTROL_RATE_CONFIG_RC_RATES_MAX, 1, 10 } },
    { "RC Y RATE",   OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rcRates[FD_YAW], 1, CONTROL_RATE_CONFIG_RC_RATES_MAX, 1, 10 } },

    { "ROLL SUPER",  OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rates[FD_ROLL],   0, CONTROL_RATE_CONFIG_RATE_MAX, 1, 10 } },
    { "PITCH SUPER", OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rates[FD_PITCH],   0, CONTROL_RATE_CONFIG_RATE_MAX, 1, 10 } },
    { "YAW SUPER",   OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rates[FD_YAW],   0, CONTROL_RATE_CONFIG_RATE_MAX, 1, 10 } },

    { "RC R EXPO",   OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rcExpo[FD_ROLL],    0, 100, 1, 10 } },
    { "RC P EXPO",   OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rcExpo[FD_PITCH],    0, 100, 1, 10 } },
    { "RC Y EXPO",   OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &rateProfile.rcExpo[FD_YAW], 0, 100, 1, 10 } },

    { "THR MID",     OME_UINT8,  NULL, &(OSD_UINT8_t) { &rateProfile.thrMid8,           0,  CONTROL_RATE_CONFIG_THR_MID_MAX,  1} },
    { "THR EXPO",    OME_UINT8,  NULL, &(OSD_UINT8_t) { &rateProfile.thrExpo8,          0,  CONTROL_RATE_CONFIG_THR_EXPO_MAX,  1} },
    { "THR HOVER",   OME_UINT8,  NULL, &(OSD_UINT8_t) { &rateProfile.thrHover8,         0,  CONTROL_RATE_CONFIG_THR_HOVER_MAX,  1} },

    { "THR LIM TYPE",OME_TAB,    NULL, &(OSD_TAB_t)   { &rateProfile.throttle_limit_type, THROTTLE_LIMIT_TYPE_COUNT - 1, lookupTableThrottleLimitType} },
    { "THR LIM %",   OME_UINT8,  NULL, &(OSD_UINT8_t) { &rateProfile.throttle_limit_percent, CONTROL_RATE_CONFIG_THROTTLE_LIMIT_PERCENT_MIN,  CONTROL_RATE_CONFIG_THROTTLE_LIMIT_PERCENT_MAX,  1} },

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuRateProfile = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "MENURATE",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_RateProfileOnEnter,
    .onExit = cmsx_RateProfileWriteback,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuRateProfileEntries
};

#ifdef USE_LAUNCH_CONTROL
static uint8_t cmsx_launchControlMode;
static uint8_t cmsx_launchControlAllowTriggerReset;
static uint8_t cmsx_launchControlThrottlePercent;
static uint8_t cmsx_launchControlAngleLimit;
static uint8_t cmsx_launchControlGain;

static const void *cmsx_launchControlOnEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    const pidProfile_t *pidProfile = pidProfiles(pidProfileIndex);

    cmsx_launchControlMode  = pidProfile->launchControlMode;
    cmsx_launchControlAllowTriggerReset  = pidProfile->launchControlAllowTriggerReset;
    cmsx_launchControlThrottlePercent  = pidProfile->launchControlThrottlePercent;
    cmsx_launchControlAngleLimit  = pidProfile->launchControlAngleLimit;
    cmsx_launchControlGain  = pidProfile->launchControlGain;

    return NULL;
}

static const void *cmsx_launchControlOnExit(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    pidProfile_t *pidProfile = pidProfilesMutable(pidProfileIndex);

    pidProfile->launchControlMode = cmsx_launchControlMode;
    pidProfile->launchControlAllowTriggerReset = cmsx_launchControlAllowTriggerReset;
    pidProfile->launchControlThrottlePercent = cmsx_launchControlThrottlePercent;
    pidProfile->launchControlAngleLimit = cmsx_launchControlAngleLimit;
    pidProfile->launchControlGain = cmsx_launchControlGain;

    return NULL;
}

static const OSD_Entry cmsx_menuLaunchControlEntries[] = {
    { "-- LAUNCH CONTROL --", OME_Label, NULL, pidProfileIndexString },

    { "MODE",             OME_TAB,   NULL, &(OSD_TAB_t)   { &cmsx_launchControlMode, LAUNCH_CONTROL_MODE_COUNT - 1, osdLaunchControlModeNames} },
    { "ALLOW RESET",      OME_Bool,  NULL, &cmsx_launchControlAllowTriggerReset },
    { "TRIGGER THROTTLE", OME_UINT8, NULL, &(OSD_UINT8_t) { &cmsx_launchControlThrottlePercent, 0,  LAUNCH_CONTROL_THROTTLE_TRIGGER_MAX, 1 }  },
    { "ANGLE LIMIT",      OME_UINT8, NULL, &(OSD_UINT8_t) { &cmsx_launchControlAngleLimit,      0,  80, 1 }  },
    { "ITERM GAIN",       OME_UINT8, NULL, &(OSD_UINT8_t) { &cmsx_launchControlGain,            0, 200, 1 }  },

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuLaunchControl = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "LAUNCH",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_launchControlOnEnter,
    .onExit = cmsx_launchControlOnExit,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuLaunchControlEntries,
};
#endif

static uint8_t  cmsx_angleP;
static uint8_t  cmsx_angleFF;
static uint8_t  cmsx_angleLimit;
static uint8_t  cmsx_angleEarthRef;

static uint8_t  cmsx_horizonStrength;
static uint8_t  cmsx_horizonLimitSticks;
static uint8_t  cmsx_horizonLimitDegrees;

static uint8_t  cmsx_throttleBoost;
static uint8_t  cmsx_thrustLinearization;
static uint8_t  cmsx_antiGravityGain;
static uint8_t  cmsx_motorOutputLimit;
static int8_t   cmsx_autoProfileCellCount;
#ifdef USE_D_MAX
static uint8_t  cmsx_d_max[XYZ_AXIS_COUNT];
static uint8_t  cmsx_d_max_gain;
static uint8_t  cmsx_d_max_advance;
#endif

#ifdef USE_BATTERY_VOLTAGE_SAG_COMPENSATION
static uint8_t  cmsx_vbat_sag_compensation;
#endif

#ifdef USE_ITERM_RELAX
static uint8_t cmsx_iterm_relax;
static uint8_t cmsx_iterm_relax_type;
static uint8_t cmsx_iterm_relax_cutoff;
#endif

#ifdef USE_FEEDFORWARD
static uint8_t cmsx_feedforward_transition;
static uint8_t cmsx_feedforward_boost;
static uint8_t cmsx_feedforward_averaging;
static uint8_t cmsx_feedforward_smooth_factor;
static uint8_t cmsx_feedforward_jitter_factor;
#endif

static uint8_t cmsx_tpa_rate;
static uint16_t cmsx_tpa_breakpoint;
static int8_t cmsx_tpa_low_rate;
static uint16_t cmsx_tpa_low_breakpoint;
static uint8_t cmsx_tpa_low_always;

static const void *cmsx_profileOtherOnEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    setProfileIndexString(pidProfileIndexString, pidProfileIndex, currentPidProfile->profileName);

    const pidProfile_t *pidProfile = pidProfiles(pidProfileIndex);

    cmsx_angleP =             pidProfile->pid[PID_LEVEL].P;
    cmsx_angleFF =            pidProfile->pid[PID_LEVEL].F;
    cmsx_angleLimit =         pidProfile->angle_limit;
    cmsx_angleEarthRef =      pidProfile->angle_earth_ref;

    cmsx_horizonStrength =    pidProfile->pid[PID_LEVEL].I;
    cmsx_horizonLimitSticks = pidProfile->pid[PID_LEVEL].D;
    cmsx_horizonLimitDegrees = pidProfile->horizon_limit_degrees;

    cmsx_antiGravityGain   = pidProfile->anti_gravity_gain;

    cmsx_throttleBoost = pidProfile->throttle_boost;
    cmsx_thrustLinearization = pidProfile->thrustLinearization;
    cmsx_motorOutputLimit = pidProfile->motor_output_limit;
    cmsx_autoProfileCellCount = pidProfile->auto_profile_cell_count;

#ifdef USE_D_MAX
    for (unsigned i = 0; i < XYZ_AXIS_COUNT; i++) {
        cmsx_d_max[i]  = pidProfile->d_max[i];
    }
    cmsx_d_max_gain = pidProfile->d_max_gain;
    cmsx_d_max_advance = pidProfile->d_max_advance;
#endif

#ifdef USE_ITERM_RELAX
    cmsx_iterm_relax = pidProfile->iterm_relax;
    cmsx_iterm_relax_type = pidProfile->iterm_relax_type;
    cmsx_iterm_relax_cutoff = pidProfile->iterm_relax_cutoff;
#endif

#ifdef USE_FEEDFORWARD
    cmsx_feedforward_transition  = pidProfile->feedforward_transition;
    cmsx_feedforward_averaging = pidProfile->feedforward_averaging;
    cmsx_feedforward_boost = pidProfile->feedforward_boost;
    cmsx_feedforward_smooth_factor = pidProfile->feedforward_smooth_factor;
    cmsx_feedforward_jitter_factor = pidProfile->feedforward_jitter_factor;
#endif

#ifdef USE_BATTERY_VOLTAGE_SAG_COMPENSATION
    cmsx_vbat_sag_compensation = pidProfile->vbat_sag_compensation;
#endif
    cmsx_tpa_rate = pidProfile->tpa_rate;
    cmsx_tpa_breakpoint = pidProfile->tpa_breakpoint;
    cmsx_tpa_low_rate = pidProfile->tpa_low_rate;
    cmsx_tpa_low_breakpoint = pidProfile->tpa_low_breakpoint;
    cmsx_tpa_low_always = pidProfile->tpa_low_always;
    cmsx_landing_disarm_threshold = pidProfile->landing_disarm_threshold;
    return NULL;
}

static const void *cmsx_profileOtherOnExit(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    pidProfile_t *pidProfile = pidProfilesMutable(pidProfileIndex);
    pidInitConfig(currentPidProfile);

    pidProfile->pid[PID_LEVEL].P = cmsx_angleP;
    pidProfile->pid[PID_LEVEL].F = cmsx_angleFF;
    pidProfile->angle_limit = cmsx_angleLimit;
    pidProfile->angle_earth_ref = cmsx_angleEarthRef;

    pidProfile->pid[PID_LEVEL].I = cmsx_horizonStrength;
    pidProfile->pid[PID_LEVEL].D = cmsx_horizonLimitSticks;
    pidProfile->horizon_limit_degrees = cmsx_horizonLimitDegrees;

    pidProfile->anti_gravity_gain   = cmsx_antiGravityGain;

    pidProfile->throttle_boost = cmsx_throttleBoost;
    pidProfile->thrustLinearization = cmsx_thrustLinearization;
    pidProfile->motor_output_limit = cmsx_motorOutputLimit;
    pidProfile->auto_profile_cell_count = cmsx_autoProfileCellCount;

#ifdef USE_D_MAX
    for (unsigned i = 0; i < XYZ_AXIS_COUNT; i++) {
        pidProfile->d_max[i] = cmsx_d_max[i];
    }
    pidProfile->d_max_gain = cmsx_d_max_gain;
    pidProfile->d_max_advance = cmsx_d_max_advance;
#endif

#ifdef USE_ITERM_RELAX
    pidProfile->iterm_relax = cmsx_iterm_relax;
    pidProfile->iterm_relax_type = cmsx_iterm_relax_type;
    pidProfile->iterm_relax_cutoff = cmsx_iterm_relax_cutoff;
#endif

#ifdef USE_FEEDFORWARD
    pidProfile->feedforward_transition = cmsx_feedforward_transition;
    pidProfile->feedforward_averaging = cmsx_feedforward_averaging;
    pidProfile->feedforward_boost = cmsx_feedforward_boost;
    pidProfile->feedforward_smooth_factor = cmsx_feedforward_smooth_factor;
    pidProfile->feedforward_jitter_factor = cmsx_feedforward_jitter_factor;
#endif

#ifdef USE_BATTERY_VOLTAGE_SAG_COMPENSATION
    pidProfile->vbat_sag_compensation = cmsx_vbat_sag_compensation;
#endif
    pidProfile->tpa_rate = cmsx_tpa_rate;
    pidProfile->tpa_breakpoint = cmsx_tpa_breakpoint;
    pidProfile->tpa_low_rate = cmsx_tpa_low_rate;
    pidProfile->tpa_low_breakpoint = cmsx_tpa_low_breakpoint;
    pidProfile->tpa_low_always = cmsx_tpa_low_always;
    pidProfile->landing_disarm_threshold = cmsx_landing_disarm_threshold;

    initEscEndpoints();
    return NULL;
}

static const OSD_Entry cmsx_menuProfileOtherEntries[] = {
    { "-- OTHER PP --", OME_Label, NULL, pidProfileIndexString },

#ifdef USE_FEEDFORWARD
    { "FF TRANSITION", OME_FLOAT,  NULL, &(OSD_FLOAT_t)  { &cmsx_feedforward_transition,        0,    100,   1, 10 } },
    { "FF AVERAGING",  OME_TAB,    NULL, &(OSD_TAB_t)    { &cmsx_feedforward_averaging,         4, lookupTableFeedforwardAveraging} },
    { "FF SMOOTHNESS", OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_feedforward_smooth_factor,     0,     FEEDFORWARD_SMOOTH_FACTOR_MAX,   1  }    },
    { "FF JITTER",     OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_feedforward_jitter_factor,     0,     FEEDFORWARD_JITTER_FACTOR_MAX,   1  }    },
    { "FF BOOST",      OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_feedforward_boost,             0,     FEEDFORWARD_BOOST_MAX,   1  }    },
#endif
    { "ANGLE P",         OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_angleP,                     0,    ANGLE_P_GAIN_MAX,   1  }    },
    { "ANGLE FF",        OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_angleFF,                    0,    200,   1  }    },
    { "ANGLE LIMIT",     OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_angleLimit,                ANGLE_LIMIT_MIN, ANGLE_LIMIT_MAX, 1 }    },
    { "ANGLE E_REF",     OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_angleEarthRef,              0,    100,   1  }    },

    { "HORZN STR",       OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_horizonStrength,            0,    HORIZON_LEVEL_STRENGTH_MAX,   1  }    },
    { "HORZN LIM_STK",   OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_horizonLimitSticks,        HORIZON_LIMIT_STICKS_MIN,    HORIZON_LIMIT_STICKS_MAX,   1  }    },
    { "HORZN LIM_DEG",   OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_horizonLimitDegrees,       10,    250,   1  }    },

    { "AG GAIN",     OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &cmsx_antiGravityGain,   ANTI_GRAVITY_GAIN_OFF, ANTI_GRAVITY_GAIN_MAX, 1, 100 }    },
#ifdef USE_THROTTLE_BOOST
    { "THR BOOST",   OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_throttleBoost,          0,    THROTTLE_BOOST_MAX,   1  }    },
#endif
#ifdef USE_THRUST_LINEARIZATION
    { "THR LINEAR",  OME_UINT8,  NULL, &(OSD_UINT8_t)  { &cmsx_thrustLinearization,    0,    THRUST_LINEARIZATION_MAX,   1  }    },
#endif
#ifdef USE_ITERM_RELAX
    { "I_RELAX",         OME_TAB,    NULL, &(OSD_TAB_t)     { &cmsx_iterm_relax,        ITERM_RELAX_COUNT - 1,      lookupTableItermRelax       } },
    { "I_RELAX TYPE",    OME_TAB,    NULL, &(OSD_TAB_t)     { &cmsx_iterm_relax_type,   ITERM_RELAX_TYPE_COUNT - 1, lookupTableItermRelaxType   } },
    { "I_RELAX CUTOFF",  OME_UINT8,  NULL, &(OSD_UINT8_t)   { &cmsx_iterm_relax_cutoff, ITERM_RELAX_CUTOFF_MIN, ITERM_RELAX_CUTOFF_MAX, 1 } },
#endif
#ifdef USE_LAUNCH_CONTROL
    {"LAUNCH CONTROL", OME_Submenu, cmsMenuChange, &cmsx_menuLaunchControl },
#endif
    { "MTR OUT LIM %",OME_UINT8, NULL, &(OSD_UINT8_t) { &cmsx_motorOutputLimit, MOTOR_OUTPUT_LIMIT_PERCENT_MIN,  MOTOR_OUTPUT_LIMIT_PERCENT_MAX,  1} },

    { "AUTO CELL CNT", OME_INT8, NULL, &(OSD_INT8_t) { &cmsx_autoProfileCellCount, AUTO_PROFILE_CELL_COUNT_CHANGE, MAX_AUTO_DETECT_CELL_COUNT, 1} },

#ifdef USE_D_MAX
    { "D_MAX ROLL",  OME_UINT8 | SLIDER_RP,  NULL, &(OSD_UINT8_t) { &cmsx_d_max[FD_ROLL],      0, 100, 1 } },
    { "D_MAX PITCH", OME_UINT8 | SLIDER_RP,  NULL, &(OSD_UINT8_t) { &cmsx_d_max[FD_PITCH],     0, 100, 1 } },
    { "D_MAX YAW",   OME_UINT8 | SLIDER_RPY,  NULL, &(OSD_UINT8_t) { &cmsx_d_max[FD_YAW],       0, 100, 1 } },
    { "D_MAX GAIN",  OME_UINT8,  NULL, &(OSD_UINT8_t) { &cmsx_d_max_gain,          0, D_MAX_GAIN_MAX, 1 } },
    { "D_MAX ADV",   OME_UINT8,  NULL, &(OSD_UINT8_t) { &cmsx_d_max_advance,       0, D_MAX_ADVANCE_MAX, 1 } },
#endif

#ifdef USE_BATTERY_VOLTAGE_SAG_COMPENSATION
    { "VBAT_SAG_COMP", OME_UINT8,  NULL, &(OSD_UINT8_t) { &cmsx_vbat_sag_compensation, 0, VBAT_SAG_COMPENSATION_MAX, 1 } },
#endif

    { "TPA RATE",      OME_FLOAT,  NULL, &(OSD_FLOAT_t) { &cmsx_tpa_rate, 0, 100, 1, 10} },
    { "TPA BRKPT",     OME_UINT16, NULL, &(OSD_UINT16_t){ &cmsx_tpa_breakpoint, 1000, 2000, 10} },
    { "TPA LOW RATE",  OME_INT8,   NULL, &(OSD_INT8_t) { &cmsx_tpa_low_rate, TPA_LOW_RATE_MIN, TPA_MAX , 1} },
    { "TPA LOW BRKPT", OME_UINT16, NULL, &(OSD_UINT16_t){ &cmsx_tpa_low_breakpoint, 1000, 2000, 10} },
    { "TPA LOW ALWYS", OME_Bool,   NULL, &cmsx_tpa_low_always },
    { "EZDISARM THR",  OME_UINT8,  NULL, &(OSD_UINT8_t) { &cmsx_landing_disarm_threshold, 0, 150, 1} },

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuProfileOther = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XPROFOTHER",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_profileOtherOnEnter,
    .onExit = cmsx_profileOtherOnExit,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuProfileOtherEntries,
};

static uint16_t gyroConfig_gyro_lpf1_static_hz;
static uint16_t gyroConfig_gyro_lpf2_static_hz;
static uint16_t gyroConfig_gyro_soft_notch_hz_1;
static uint16_t gyroConfig_gyro_soft_notch_cutoff_1;
static uint16_t gyroConfig_gyro_soft_notch_hz_2;
static uint16_t gyroConfig_gyro_soft_notch_cutoff_2;

static const void *cmsx_menuGyro_onEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    gyroConfig_gyro_lpf1_static_hz =  gyroConfig()->gyro_lpf1_static_hz;
    gyroConfig_gyro_lpf2_static_hz =  gyroConfig()->gyro_lpf2_static_hz;
    gyroConfig_gyro_soft_notch_hz_1 = gyroConfig()->gyro_soft_notch_hz_1;
    gyroConfig_gyro_soft_notch_cutoff_1 = gyroConfig()->gyro_soft_notch_cutoff_1;
    gyroConfig_gyro_soft_notch_hz_2 = gyroConfig()->gyro_soft_notch_hz_2;
    gyroConfig_gyro_soft_notch_cutoff_2 = gyroConfig()->gyro_soft_notch_cutoff_2;

    return NULL;
}

static const void *cmsx_menuGyro_onExit(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    gyroConfigMutable()->gyro_lpf1_static_hz =  gyroConfig_gyro_lpf1_static_hz;
    gyroConfigMutable()->gyro_lpf2_static_hz =  gyroConfig_gyro_lpf2_static_hz;
    gyroConfigMutable()->gyro_soft_notch_hz_1 = gyroConfig_gyro_soft_notch_hz_1;
    gyroConfigMutable()->gyro_soft_notch_cutoff_1 = gyroConfig_gyro_soft_notch_cutoff_1;
    gyroConfigMutable()->gyro_soft_notch_hz_2 = gyroConfig_gyro_soft_notch_hz_2;
    gyroConfigMutable()->gyro_soft_notch_cutoff_2 = gyroConfig_gyro_soft_notch_cutoff_2;

    return NULL;
}

static const OSD_Entry cmsx_menuFilterGlobalEntries[] =
{
    { "-- FILTER GLB  --", OME_Label, NULL, NULL },

    { "GYRO LPF1",  OME_UINT16 | SLIDER_GYRO, NULL, &(OSD_UINT16_t) { &gyroConfig_gyro_lpf1_static_hz, 0, LPF_MAX_HZ, 1 } },
#ifdef USE_GYRO_LPF2
    { "GYRO LPF2",  OME_UINT16 | SLIDER_GYRO, NULL, &(OSD_UINT16_t) { &gyroConfig_gyro_lpf2_static_hz,  0, LPF_MAX_HZ, 1 } },
#endif
    { "GYRO NF1",   OME_UINT16, NULL, &(OSD_UINT16_t) { &gyroConfig_gyro_soft_notch_hz_1,     0, 500, 1 } },
    { "GYRO NF1C",  OME_UINT16, NULL, &(OSD_UINT16_t) { &gyroConfig_gyro_soft_notch_cutoff_1, 0, 500, 1 } },
    { "GYRO NF2",   OME_UINT16, NULL, &(OSD_UINT16_t) { &gyroConfig_gyro_soft_notch_hz_2,     0, 500, 1 } },
    { "GYRO NF2C",  OME_UINT16, NULL, &(OSD_UINT16_t) { &gyroConfig_gyro_soft_notch_cutoff_2, 0, 500, 1 } },

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuFilterGlobal = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XFLTGLB",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_menuGyro_onEnter,
    .onExit = cmsx_menuGyro_onExit,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuFilterGlobalEntries,
};

#if (defined(USE_DYN_NOTCH_FILTER) || defined(USE_DYN_LPF)) && defined(USE_EXTENDED_CMS_MENUS)

#ifdef USE_DYN_NOTCH_FILTER
static uint16_t dynFiltNotchMaxHz;
static uint8_t  dynFiltNotchCount;
static uint16_t dynFiltNotchQ;
static uint16_t dynFiltNotchMinHz;
#endif
#ifdef USE_DYN_LPF
static uint16_t gyroLpfDynMin;
static uint16_t gyroLpfDynMax;
static uint8_t gyroLpfDynExpo;
static uint16_t dtermLpfDynMin;
static uint16_t dtermLpfDynMax;
static uint8_t dtermLpfDynExpo;
#endif

static const void *cmsx_menuDynFilt_onEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

#ifdef USE_DYN_NOTCH_FILTER
    dynFiltNotchMaxHz   = dynNotchConfig()->dyn_notch_max_hz;
    dynFiltNotchCount   = dynNotchConfig()->dyn_notch_count;
    dynFiltNotchQ       = dynNotchConfig()->dyn_notch_q;
    dynFiltNotchMinHz   = dynNotchConfig()->dyn_notch_min_hz;
#endif
#ifdef USE_DYN_LPF
    const pidProfile_t *pidProfile = pidProfiles(pidProfileIndex);
    gyroLpfDynMin   = gyroConfig()->gyro_lpf1_dyn_min_hz;
    gyroLpfDynMax   = gyroConfig()->gyro_lpf1_dyn_max_hz;
    gyroLpfDynExpo  = gyroConfig()->gyro_lpf1_dyn_expo;
    dtermLpfDynMin  = pidProfile->dterm_lpf1_dyn_min_hz;
    dtermLpfDynMax  = pidProfile->dterm_lpf1_dyn_max_hz;
    dtermLpfDynExpo = pidProfile->dterm_lpf1_dyn_expo;
#endif

    return NULL;
}

static const void *cmsx_menuDynFilt_onExit(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

#ifdef USE_DYN_NOTCH_FILTER
    dynNotchConfigMutable()->dyn_notch_max_hz        = dynFiltNotchMaxHz;
    dynNotchConfigMutable()->dyn_notch_count         = dynFiltNotchCount;
    dynNotchConfigMutable()->dyn_notch_q             = dynFiltNotchQ;
    dynNotchConfigMutable()->dyn_notch_min_hz        = dynFiltNotchMinHz;
#endif
#ifdef USE_DYN_LPF
    pidProfile_t *pidProfile = currentPidProfile;
    gyroConfigMutable()->gyro_lpf1_dyn_min_hz = gyroLpfDynMin;
    gyroConfigMutable()->gyro_lpf1_dyn_max_hz = gyroLpfDynMax;
    gyroConfigMutable()->gyro_lpf1_dyn_expo   = gyroLpfDynExpo;
    pidProfile->dterm_lpf1_dyn_min_hz         = dtermLpfDynMin;
    pidProfile->dterm_lpf1_dyn_max_hz         = dtermLpfDynMax;
    pidProfile->dterm_lpf1_dyn_expo           = dtermLpfDynExpo;
#endif

    return NULL;
}

static const OSD_Entry cmsx_menuDynFiltEntries[] =
{
    { "-- DYN FILT --", OME_Label, NULL, NULL },

#ifdef USE_DYN_NOTCH_FILTER
    { "NOTCH COUNT",    OME_UINT8,  NULL, &(OSD_UINT8_t)  { &dynFiltNotchCount,   0, DYN_NOTCH_COUNT_MAX, 1 } },
    { "NOTCH Q",        OME_UINT16, NULL, &(OSD_UINT16_t) { &dynFiltNotchQ,       DYN_NOTCH_Q_MIN, DYN_NOTCH_Q_MAX, 1 } },
    { "NOTCH MIN HZ",   OME_UINT16, NULL, &(OSD_UINT16_t) { &dynFiltNotchMinHz,   DYN_NOTCH_MIN_HZ_MIN, DYN_NOTCH_MIN_HZ_MAX, 1 } },
    { "NOTCH MAX HZ",   OME_UINT16, NULL, &(OSD_UINT16_t) { &dynFiltNotchMaxHz,   DYN_NOTCH_MAX_HZ_MIN, DYN_NOTCH_MAX_HZ_MAX, 1 } },
#endif

#ifdef USE_DYN_LPF
    { "GYRO DLPF MIN",   OME_UINT16 | SLIDER_GYRO, NULL, &(OSD_UINT16_t) { &gyroLpfDynMin,  0, DYN_LPF_MAX_HZ, 1 } },
    { "GYRO DLPF MAX",   OME_UINT16 | SLIDER_GYRO, NULL, &(OSD_UINT16_t) { &gyroLpfDynMax,  0, DYN_LPF_MAX_HZ, 1 } },
    { "GYRO DLPF EXPO",  OME_UINT8, NULL, &(OSD_UINT8_t) { &gyroLpfDynExpo,   0, 10, 1 } },
    { "DTERM DLPF MIN",  OME_UINT16 | SLIDER_DTERM, NULL, &(OSD_UINT16_t) { &dtermLpfDynMin, 0, DYN_LPF_MAX_HZ, 1 } },
    { "DTERM DLPF MAX",  OME_UINT16 | SLIDER_DTERM, NULL, &(OSD_UINT16_t) { &dtermLpfDynMax, 0, DYN_LPF_MAX_HZ, 1 } },
    { "DTERM DLPF EXPO", OME_UINT8, NULL, &(OSD_UINT8_t) { &dtermLpfDynExpo,  0, DTERM_LPF1_DYN_EXPO_MAX, 1 } },
#endif

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuDynFilt = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XDYNFLT",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_menuDynFilt_onEnter,
    .onExit = cmsx_menuDynFilt_onExit,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuDynFiltEntries,
};

#endif

static uint16_t cmsx_dterm_lpf1_static_hz;
static uint16_t cmsx_dterm_lpf2_static_hz;
static uint16_t cmsx_dterm_notch_hz;
static uint16_t cmsx_dterm_notch_cutoff;
static uint16_t cmsx_yaw_lowpass_hz;

static const void *cmsx_FilterPerProfileRead(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    const pidProfile_t *pidProfile = pidProfiles(pidProfileIndex);

    cmsx_dterm_lpf1_static_hz   = pidProfile->dterm_lpf1_static_hz;
    cmsx_dterm_lpf2_static_hz   = pidProfile->dterm_lpf2_static_hz;
    cmsx_dterm_notch_hz         = pidProfile->dterm_notch_hz;
    cmsx_dterm_notch_cutoff     = pidProfile->dterm_notch_cutoff;
    cmsx_yaw_lowpass_hz         = pidProfile->yaw_lowpass_hz;

    return NULL;
}

static const void *cmsx_FilterPerProfileWriteback(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    pidProfile_t *pidProfile = currentPidProfile;

    pidProfile->dterm_lpf1_static_hz  = cmsx_dterm_lpf1_static_hz;
    pidProfile->dterm_lpf2_static_hz  = cmsx_dterm_lpf2_static_hz;
    pidProfile->dterm_notch_hz        = cmsx_dterm_notch_hz;
    pidProfile->dterm_notch_cutoff    = cmsx_dterm_notch_cutoff;
    pidProfile->yaw_lowpass_hz        = cmsx_yaw_lowpass_hz;

    return NULL;
}

static const OSD_Entry cmsx_menuFilterPerProfileEntries[] =
{
    { "-- FILTER PP  --", OME_Label, NULL, NULL },

    { "DTERM LPF1", OME_UINT16 | SLIDER_DTERM, NULL, &(OSD_UINT16_t){ &cmsx_dterm_lpf1_static_hz, 0, LPF_MAX_HZ, 1 } },
    { "DTERM LPF2", OME_UINT16 | SLIDER_DTERM, NULL, &(OSD_UINT16_t){ &cmsx_dterm_lpf2_static_hz, 0, LPF_MAX_HZ, 1 } },
    { "DTERM NF",   OME_UINT16, NULL, &(OSD_UINT16_t){ &cmsx_dterm_notch_hz,       0, LPF_MAX_HZ, 1 } },
    { "DTERM NFCO", OME_UINT16, NULL, &(OSD_UINT16_t){ &cmsx_dterm_notch_cutoff,   0, LPF_MAX_HZ, 1 } },
    { "YAW LPF",    OME_UINT16, NULL, &(OSD_UINT16_t){ &cmsx_yaw_lowpass_hz,       0, YAW_LOWPASS_HZ_MAX, 1 } },

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuFilterPerProfile = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XFLTPP",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_FilterPerProfileRead,
    .onExit = cmsx_FilterPerProfileWriteback,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuFilterPerProfileEntries,
};

#if ENABLE_PSAS
static uint8_t temp_psas_stick_gain[XYZ_AXIS_COUNT];
static uint16_t temp_psas_damping_gain[XYZ_AXIS_COUNT];
static uint16_t temp_psas_pitch_stability_gain;
static uint16_t temp_psas_yaw_stability_gain;
static uint16_t temp_psas_pitch_accel_p_gain;
static uint8_t temp_psas_pitch_accel_i_gain;
static uint8_t temp_psas_pitch_accel_max;
static uint8_t temp_psas_pitch_accel_min;
static uint8_t temp_psas_lift_c_limit;
static uint8_t temp_psas_aoa_limiter_gain;
static uint8_t temp_psas_aoa_limiter_forecast_time;
static uint8_t temp_psas_aoa_limiter_tau_return;
static uint16_t temp_psas_wing_load;

static uint8_t temp_psas_speed_main_curve_enabled_roll;
static uint8_t temp_psas_speed_main_curve_enabled_pitch;
static uint8_t temp_psas_speed_main_curve_enabled_yaw;
static uint8_t temp_psas_speed_stick_curve_enabled_roll;
static uint8_t temp_psas_speed_stick_curve_enabled_pitch;
static uint8_t temp_psas_speed_stick_curve_enabled_yaw;
static uint8_t temp_psas_speed_optimum_vref;
static uint8_t temp_psas_speed_main_curve_power;
static uint16_t temp_psas_speed_main_curve_min;
static uint16_t temp_psas_speed_main_curve_max;
static uint8_t temp_psas_speed_roll_stick_curve_power;
static uint16_t temp_psas_speed_stick_curve_min;
static uint16_t temp_psas_speed_stick_curve_max;

static uint8_t temp_psas_trim_enabled_roll;
static uint8_t temp_psas_trim_enabled_pitch;
static uint8_t temp_psas_trim_enabled_yaw;
static uint8_t temp_psas_trim_deadband;
static uint16_t temp_psas_trim_lowpass_time;
static uint8_t temp_psas_trim_rate;
static uint8_t temp_psas_trim_limit;
static uint16_t temp_psas_trim_tau_reset;
static int8_t temp_psas_trim_neutral[XYZ_AXIS_COUNT];

static const void *cmsx_PsasRead(void)
{
    const psasProfile_t *psasProfile = currentPsasProfile;
    for (uint8_t i = 0; i < 3; i++) {
        temp_psas_stick_gain[i] = psasProfile->psas_stick_gain[i];
        temp_psas_damping_gain[i] = psasProfile->psas_damping_gain[i];
        temp_psas_trim_neutral[i] = psasProfile->psas_trim_neutral[i];
    }

    temp_psas_pitch_stability_gain = psasProfile->psas_pitch_stability_gain;
    temp_psas_yaw_stability_gain = psasProfile->psas_yaw_stability_gain;
    temp_psas_pitch_accel_p_gain = psasProfile->psas_pitch_accel_p_gain;
    temp_psas_pitch_accel_i_gain = psasProfile->psas_pitch_accel_i_gain;
    temp_psas_pitch_accel_max = psasProfile->psas_pitch_accel_max;
    temp_psas_pitch_accel_min = psasProfile->psas_pitch_accel_min;
    temp_psas_lift_c_limit = psasProfile->psas_lift_c_limit;
    temp_psas_aoa_limiter_gain = psasProfile->psas_aoa_limiter_gain;
    temp_psas_aoa_limiter_forecast_time = psasProfile->psas_aoa_limiter_forecast_time;
    temp_psas_aoa_limiter_tau_return = psasProfile->psas_aoa_limiter_tau_return;
    temp_psas_wing_load = psasProfile->psas_wing_load;

    temp_psas_speed_main_curve_enabled_roll = (psasProfile->psas_speed_curve_enabled_mask & 1) ? 1 : 0;
    temp_psas_speed_main_curve_enabled_pitch = (psasProfile->psas_speed_curve_enabled_mask & 2) ? 1 : 0;
    temp_psas_speed_main_curve_enabled_yaw = (psasProfile->psas_speed_curve_enabled_mask & 4) ? 1 : 0;
    temp_psas_speed_stick_curve_enabled_roll = (psasProfile->psas_speed_curve_enabled_mask & 8) ? 1 : 0;
    temp_psas_speed_stick_curve_enabled_pitch = (psasProfile->psas_speed_curve_enabled_mask & 16) ? 1 : 0;
    temp_psas_speed_stick_curve_enabled_yaw = (psasProfile->psas_speed_curve_enabled_mask & 32) ? 1 : 0;
    temp_psas_speed_optimum_vref =  psasProfile->psas_speed_optimum_vref;
    temp_psas_speed_main_curve_power =  psasProfile->psas_speed_main_curve_power;
    temp_psas_speed_main_curve_min =  psasProfile->psas_speed_main_curve_min;
    temp_psas_speed_main_curve_max =  psasProfile->psas_speed_main_curve_max;
    temp_psas_speed_roll_stick_curve_power =  psasProfile->psas_speed_roll_stick_curve_power;
    temp_psas_speed_stick_curve_min =  psasProfile->psas_speed_stick_curve_min;
    temp_psas_speed_stick_curve_max =  psasProfile->psas_speed_stick_curve_max;

    temp_psas_trim_enabled_roll  = (psasProfile->psas_trim_enabled_mask & 1) ? 1 : 0;
    temp_psas_trim_enabled_pitch = (psasProfile->psas_trim_enabled_mask & 2) ? 1 : 0;
    temp_psas_trim_enabled_yaw   = (psasProfile->psas_trim_enabled_mask & 4) ? 1 : 0;
    temp_psas_trim_deadband =  psasProfile->psas_trim_deadband;
    temp_psas_trim_lowpass_time =  psasProfile->psas_trim_lowpass_time;
    temp_psas_trim_rate =  psasProfile->psas_trim_rate;
    temp_psas_trim_limit =  psasProfile->psas_trim_limit;
    temp_psas_trim_tau_reset =  psasProfile->psas_trim_tau_reset;

    return NULL;
}

static uint8_t psasProfileIndexAtEnter;

static const void *cmsx_PsasOnEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    psasProfileIndexAtEnter = getCurrentPsasProfileIndex();
    setProfileIndexString(psasProfileIndexString, getCurrentPsasProfileIndex(), currentPsasProfile->profileName);
    cmsx_PsasRead();

    return NULL;
}

static const void *cmsx_PsasWriteback(displayPort_t *pDisp, const OSD_Entry *self)
{
    UNUSED(pDisp);
    UNUSED(self);

    psasProfile_t *psasProfile = psasProfilesMutable(psasProfileIndexAtEnter);
    for (uint8_t i = 0; i < 3; i++) {
        psasProfile->psas_stick_gain[i] = temp_psas_stick_gain[i];
        psasProfile->psas_damping_gain[i] = temp_psas_damping_gain[i];
        psasProfile->psas_trim_neutral[i] = temp_psas_trim_neutral[i];
    }

    psasProfile->psas_pitch_stability_gain = temp_psas_pitch_stability_gain;
    psasProfile->psas_yaw_stability_gain = temp_psas_yaw_stability_gain;
    psasProfile->psas_pitch_accel_p_gain = temp_psas_pitch_accel_p_gain;
    psasProfile->psas_pitch_accel_i_gain = temp_psas_pitch_accel_i_gain;
    psasProfile->psas_pitch_accel_max = temp_psas_pitch_accel_max;
    psasProfile->psas_pitch_accel_min = temp_psas_pitch_accel_min;
    psasProfile->psas_lift_c_limit = temp_psas_lift_c_limit;
    psasProfile->psas_aoa_limiter_gain = temp_psas_aoa_limiter_gain;
    psasProfile->psas_aoa_limiter_forecast_time = temp_psas_aoa_limiter_forecast_time;
    psasProfile->psas_aoa_limiter_tau_return = temp_psas_aoa_limiter_tau_return;
    psasProfile->psas_wing_load = temp_psas_wing_load;

    uint8_t mask = 0;
    if (temp_psas_speed_main_curve_enabled_roll)  mask |= 1;
    if (temp_psas_speed_main_curve_enabled_pitch) mask |= 2;
    if (temp_psas_speed_main_curve_enabled_yaw)   mask |= 4;
    if (temp_psas_speed_stick_curve_enabled_roll)  mask |= 8;
    if (temp_psas_speed_stick_curve_enabled_pitch) mask |= 16;
    if (temp_psas_speed_stick_curve_enabled_yaw)   mask |= 32;
    psasProfile->psas_speed_curve_enabled_mask = mask;
    psasProfile->psas_speed_optimum_vref = temp_psas_speed_optimum_vref;
    psasProfile->psas_speed_main_curve_power = temp_psas_speed_main_curve_power;
    psasProfile->psas_speed_main_curve_min = temp_psas_speed_main_curve_min;
    psasProfile->psas_speed_main_curve_max = temp_psas_speed_main_curve_max;
    psasProfile->psas_speed_roll_stick_curve_power = temp_psas_speed_roll_stick_curve_power;
    psasProfile->psas_speed_stick_curve_min = temp_psas_speed_stick_curve_min;
    psasProfile->psas_speed_stick_curve_max = temp_psas_speed_stick_curve_max;

    mask = 0;
    if (temp_psas_trim_enabled_roll)  mask |= 1;
    if (temp_psas_trim_enabled_pitch) mask |= 2;
    if (temp_psas_trim_enabled_yaw)   mask |= 4;
    psasProfile->psas_trim_enabled_mask = mask;
    psasProfile->psas_trim_deadband = temp_psas_trim_deadband;
    psasProfile->psas_trim_lowpass_time = temp_psas_trim_lowpass_time;
    psasProfile->psas_trim_rate = temp_psas_trim_rate;
    psasProfile->psas_trim_limit = temp_psas_trim_limit;
    psasProfile->psas_trim_tau_reset = temp_psas_trim_tau_reset;

    psasInit(currentPsasProfile);

    return NULL;
}

static const void *cmsx_psasProfileIndexOnChange(displayPort_t *displayPort, const void *ptr)
{
    UNUSED(displayPort);
    UNUSED(ptr);

    psasProfileIndex = tmpPsasProfileIndex;
    changePsasProfile(psasProfileIndex);

    return NULL;
}

static OSD_Entry cmsx_menuPsasEntries[] =
{
    { "-- PSAS --", OME_Label, NULL, psasProfileIndexString},
    { "-- PILOT --", OME_Label, NULL, NULL},
    { "ROLL", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_stick_gain[PID_ROLL], PSAS_STICK_GAIN_MIN, PSAS_STICK_GAIN_MAX, 1 }},
    { "PITCH", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_stick_gain[PID_PITCH], PSAS_STICK_GAIN_MIN, PSAS_STICK_GAIN_MAX, 1 }},
    { "YAW", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_stick_gain[PID_YAW], 0, PSAS_STICK_GAIN_MAX, 1 }},

    { "-- DAMPING --", OME_Label, NULL, NULL},
    { "ROLL", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_damping_gain[PID_ROLL], 0, PSAS_DAMPING_GAIN_MAX, 1 }},
    { "PITCH", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_damping_gain[PID_PITCH], 0, PSAS_DAMPING_GAIN_MAX, 10 }},
    { "YAW", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_damping_gain[PID_YAW], 0, PSAS_DAMPING_GAIN_MAX, 10 }},

    { "-- STABILITY --", OME_Label, NULL, NULL},
    { "PITCH", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_pitch_stability_gain, 0, PSAS_STABILITY_GAIN_MAX, 1 }},
    { "YAW", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_yaw_stability_gain, 0, PSAS_STABILITY_GAIN_MAX, 1 }},

    { "-- ACC Z CONTROLLER --", OME_Label, NULL, NULL},
    { "ACC Z I", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_pitch_accel_i_gain, 0, PSAS_PITCH_ACCEL_I_GAIN_MAX, 1 }},
    { "ACC Z P", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_pitch_accel_p_gain, 0, PSAS_PITCH_ACCEL_P_GAIN_MAX, 10 }},
    { "ACC Z MAX", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_pitch_accel_max, PSAS_PITCH_POSITIVE_ACCEL_MIN, PSAS_PITCH_POSITIVE_ACCEL_MAX, 1 }},
    { "ACC Z MIN", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_pitch_accel_min, PSAS_PITCH_NEGATIVE_ACCEL_MIN, PSAS_PITCH_NEGATIVE_ACCEL_MAX, 1 }},

    { "-- AOA LIMITER --", OME_Label, NULL, NULL},
    { "WING LOAD", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_wing_load, 0, PSAS_WING_LOAD_MAX, 1 }},
    { "I", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_aoa_limiter_gain, 0, PSAS_AOA_LIMITER_GAIN_MAX, 1 }},
    { "LIMIT", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_lift_c_limit, PSAS_LIFT_C_LIMIT_MIN, PSAS_LIFT_C_LIMIT_MAX, 1 }},
    { "FORECAST", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_aoa_limiter_forecast_time, 0, PSAS_AOA_LIMITER_FORECAST_TIME_MAX, 1 }},
    { "T RETURN", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_aoa_limiter_tau_return, PSAS_AOA_LIMITER_TAU_RETURN_MIN, PSAS_AOA_LIMITER_TAU_RETURN_MAX, 1 }},

    { "-- MAIN SPEED CURVE --", OME_Label, NULL, NULL},
    { "CURVE ENABLE",   OME_Label, NULL, NULL },
    { "ROLL",        OME_Bool,  NULL, &temp_psas_speed_main_curve_enabled_roll  },
    { "PITCH",       OME_Bool,  NULL, &temp_psas_speed_main_curve_enabled_pitch },
    { "YAW",         OME_Bool,  NULL, &temp_psas_speed_main_curve_enabled_yaw   },
    { "REF. SPEED", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_speed_optimum_vref, PSAS_SPEED_OPTIMUM_VREF_MIN, PSAS_SPEED_OPTIMUM_VREF_MAX, 1 }},
    { "POWER", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_speed_main_curve_power, PSAS_SPEED_CURVE_POWER_MIN, PSAS_SPEED_CURVE_POWER_MAX, 1 }},
    { "MIN", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_speed_main_curve_min, PSAS_SPEED_CURVE_MINIMUM_MIN, PSAS_SPEED_CURVE_MINIMUM_MAX, 1 }},
    { "MAX", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_speed_main_curve_max, PSAS_SPEED_CURVE_MAXIMUM_MIN, PSAS_SPEED_CURVE_MAXIMUM_MAX, 1 }},

    { "-- STICK SPEED CURVE --", OME_Label, NULL, NULL},
    { "CURVE ENABLE",   OME_Label, NULL, NULL },
    { "ROLL",        OME_Bool,  NULL, &temp_psas_speed_stick_curve_enabled_roll  },
    { "PITCH",       OME_Bool,  NULL, &temp_psas_speed_stick_curve_enabled_pitch },
    { "YAW",         OME_Bool,  NULL, &temp_psas_speed_stick_curve_enabled_yaw   },
    { "ROLL POWER", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_speed_roll_stick_curve_power, PSAS_SPEED_CURVE_POWER_MIN, PSAS_SPEED_CURVE_POWER_MAX, 1 }},
    { "MIN", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_speed_stick_curve_min, PSAS_SPEED_CURVE_MINIMUM_MIN, PSAS_SPEED_CURVE_MINIMUM_MAX, 1 }},
    { "MAX", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_speed_stick_curve_max, PSAS_SPEED_CURVE_MAXIMUM_MIN, PSAS_SPEED_CURVE_MAXIMUM_MAX, 1 }},

    { "-- TRIMMING ASSISTANT --", OME_Label, NULL, NULL},
    { "TRIM ENABLE",   OME_Label, NULL, NULL },
    { "ROLL",        OME_Bool,  NULL, &temp_psas_trim_enabled_roll  },
    { "PITCH",       OME_Bool,  NULL, &temp_psas_trim_enabled_pitch },
    { "YAW",         OME_Bool,  NULL, &temp_psas_trim_enabled_yaw   },
    { "DEADBAND", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_trim_deadband, PSAS_TRIM_DEADBAND_MIN, PSAS_TRIM_DEADBAND_MAX, 1 }},
    { "LPF", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_trim_lowpass_time, PSAS_TRIM_LOWPASS_TIME_MIN, PSAS_TRIM_LOWPASS_TIME_MAX, 100 }},
    { "RATE", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_trim_rate, PSAS_TRIM_RATE_MIN, PSAS_TRIM_RATE_MAX, 1 }},
    { "LIMIT", OME_UINT8, NULL, &(OSD_UINT8_t){ &temp_psas_trim_limit, PSAS_TRIMMING_OUTPUT_RANGE_MIN, PSAS_TRIMMING_OUTPUT_RANGE, 1 }},
    { "TAU RESET", OME_UINT16, NULL, &(OSD_UINT16_t){ &temp_psas_trim_tau_reset, PSAS_TRIM_TAU_RESET_MIN, PSAS_TRIM_TAU_RESET_MAX, 10 }},
    { "ROLL NEUTRAL", OME_INT8, NULL, &(OSD_INT8_t){ &temp_psas_trim_neutral[PID_ROLL],
                                                    -PSAS_TRIMMING_OUTPUT_RANGE, PSAS_TRIMMING_OUTPUT_RANGE, 1 }},
    { "PITCH NEUTRAL", OME_INT8, NULL, &(OSD_INT8_t){ &temp_psas_trim_neutral[PID_PITCH],
                                                    -PSAS_TRIMMING_OUTPUT_RANGE, PSAS_TRIMMING_OUTPUT_RANGE, 1 }},
    { "YAW NEUTRAL", OME_INT8, NULL, &(OSD_INT8_t){ &temp_psas_trim_neutral[PID_YAW],
                                                    -PSAS_TRIMMING_OUTPUT_RANGE, PSAS_TRIMMING_OUTPUT_RANGE, 1 }},

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

static CMS_Menu cmsx_menuPSAS = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XPSAS",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_PsasOnEnter,
    .onExit = cmsx_PsasWriteback,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuPsasEntries
};
#endif


#ifdef USE_EXTENDED_CMS_MENUS

static uint8_t cmsx_dstPidProfile;
static uint8_t cmsx_dstControlRateProfile;

static const char * const cmsx_ProfileNames[] = {
    "-",
    "1",
    "2",
    "3"
};

static OSD_TAB_t cmsx_PidProfileTable = { &cmsx_dstPidProfile, 3, cmsx_ProfileNames };
static OSD_TAB_t cmsx_ControlRateProfileTable = { &cmsx_dstControlRateProfile, 3, cmsx_ProfileNames };

static const void *cmsx_menuCopyProfile_onEnter(displayPort_t *pDisp)
{
    UNUSED(pDisp);

    cmsx_dstPidProfile = 0;
    cmsx_dstControlRateProfile = 0;

    return NULL;
}

static const void *cmsx_CopyPidProfile(displayPort_t *pDisplay, const void *ptr)
{
    UNUSED(pDisplay);
    UNUSED(ptr);

    if (cmsx_dstPidProfile > 0) {
        pidCopyProfile(cmsx_dstPidProfile - 1, getCurrentPidProfileIndex());
    }

    return NULL;
}

static const void *cmsx_CopyControlRateProfile(displayPort_t *pDisplay, const void *ptr)
{
    UNUSED(pDisplay);
    UNUSED(ptr);

    if (cmsx_dstControlRateProfile > 0) {
        copyControlRateProfile(cmsx_dstControlRateProfile - 1, getCurrentControlRateProfileIndex());
    }

    return NULL;
}

static const OSD_Entry cmsx_menuCopyProfileEntries[] =
{
    { "-- COPY PROFILE --", OME_Label, NULL, NULL},

    { "CPY PID PROF TO",   OME_TAB,      NULL,                        &cmsx_PidProfileTable },
    { "COPY PP",           OME_Funcall,  cmsx_CopyPidProfile,         NULL },
    { "CPY RATE PROF TO",  OME_TAB,      NULL,                        &cmsx_ControlRateProfileTable },
    { "COPY RP",           OME_Funcall,  cmsx_CopyControlRateProfile, NULL },

    { "BACK", OME_Back, NULL, NULL },
    { NULL, OME_END, NULL, NULL}
};

CMS_Menu cmsx_menuCopyProfile = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XCPY",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_menuCopyProfile_onEnter,
    .onExit = NULL,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuCopyProfileEntries,
};

#endif

static const OSD_Entry cmsx_menuImuEntries[] =
{
    { "-- PROFILE --", OME_Label, NULL, NULL},

    {"PID PROF",  OME_TAB,     cmsx_profileIndexOnChange,     &(OSD_TAB_t){&tmpPidProfileIndex, PID_PROFILE_COUNT-1, pidProfileNamePtrs}},
    {"PID",       OME_Submenu, cmsMenuChange,                 &cmsx_menuPid},
#if ENABLE_PSAS
    {"PSAS PROF", OME_TAB,     cmsx_psasProfileIndexOnChange, &(OSD_TAB_t){&tmpPsasProfileIndex, PSAS_PROFILE_COUNT-1, psasProfileNamePtrs}},
    {"PSAS",      OME_Submenu, cmsMenuChange,                 &cmsx_menuPSAS},
#endif
#ifdef USE_SIMPLIFIED_TUNING
    {"SIMPLIFIED TUNING",   OME_Submenu, cmsMenuChange,                 &cmsx_menuSimplifiedTuning},
#endif
    {"MISC PP",   OME_Submenu, cmsMenuChange,                 &cmsx_menuProfileOther},
    {"FILT PP",   OME_Submenu, cmsMenuChange,                 &cmsx_menuFilterPerProfile},

    {"RATE PROF", OME_TAB,   cmsx_rateProfileIndexOnChange, &(OSD_TAB_t){&tmpRateProfileIndex, CONTROL_RATE_PROFILE_COUNT-1, rateProfileNamePtrs}},
    {"RATE",      OME_Submenu, cmsMenuChange,                 &cmsx_menuRateProfile},

    {"FILT GLB",  OME_Submenu, cmsMenuChange,                 &cmsx_menuFilterGlobal},
#if  (defined(USE_DYN_NOTCH_FILTER) || defined(USE_DYN_LPF)) && defined(USE_EXTENDED_CMS_MENUS)
    {"DYN FILT",  OME_Submenu, cmsMenuChange,                 &cmsx_menuDynFilt},
#endif

#ifdef USE_EXTENDED_CMS_MENUS
    {"COPY PROF", OME_Submenu, cmsMenuChange,                 &cmsx_menuCopyProfile},
#endif /* USE_EXTENDED_CMS_MENUS */

    {"BACK", OME_Back, NULL, NULL},
    {NULL, OME_END, NULL, NULL}
};

CMS_Menu cmsx_menuImu = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "XIMU",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_menuImu_onEnter,
    .onExit = cmsx_menuImu_onExit,
    .onDisplayUpdate = NULL,
    .entries = cmsx_menuImuEntries,
};

#endif // CMS
