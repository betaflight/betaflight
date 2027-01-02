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
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include <errno.h>
#include <time.h>

#include "common/maths.h"

#include "build/debug.h"

#include "drivers/adc.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/dma.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor_impl.h"
#include "drivers/serial.h"
#include "drivers/serial_tcp.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/usb_io.h"
#include "drivers/pwm_output.h"
#include "drivers/servo_impl.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/light_led.h"

#include "drivers/timer.h"
#include "timer_def.h"

#include "drivers/accgyro/accgyro_virtual.h"
#include "drivers/barometer/barometer_virtual.h"
#include "drivers/compass/compass_virtual.h"
#include "drivers/pitot/pitot_virtual.h"
#include "flight/imu.h"
#include "flight/position.h"
#include "flight/rpm_filter.h"

#include "config/feature.h"
#include "config/config.h"
#include "config/config_streamer.h"
#include "config/config_streamer_impl.h"
#include "config/config_eeprom_impl.h"

#include "scheduler/scheduler.h"

#include "pg/rx.h"
#include "pg/motor.h"

#include "rx/rx.h"
#include "rx/spektrum.h"

#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"
#include "sensors/adcinternal.h"
#include "sensors/current.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"
#include "sensors/voltage.h"
#include "pg/flight_plan.h"

#include "io/gps.h"
#include "io/gps_virtual.h"

#include "dyad.h"
#include "udplink.h"
#include "sitl_attitude.h"
#include "sitl_sensors.h"
#include "sitl_gyro.h"
#include "sitl_rate.h"
#include "sitl_dshot.h"
#ifdef _WIN32
#include "sitl_win32.h"
#endif

// ENABLE_GAZEBO_BRIDGE selects the Gazebo-specific packet handling below
// (pressure derived from altitude, attitude quaternion conjugation). target.h
// defaults it to 1; configs set 0 for the legacy bridges. Require it to be
// explicitly 0 or 1 so an accidental non-boolean value (which would quietly read
// as "Gazebo") fails the build instead.
STATIC_ASSERT((ENABLE_GAZEBO_BRIDGE) == 0 || (ENABLE_GAZEBO_BRIDGE) == 1,
              ENABLE_GAZEBO_BRIDGE_must_be_0_or_1);

uint32_t SystemCoreClock;

#if ENABLE_SITL_RPM
STATIC_ASSERT(offsetof(fdm_packet, motor_period_us) == 192 && sizeof(fdm_packet) == 224, sitl_motor_period_layout);
static sitlDshotSample_t dshotSample;
static bool dshotBidir;
#endif // ENABLE_SITL_RPM

static rc_packet rcPkt;
static servo_packet pwmPkt;
static servo_packet_raw pwmRawPkt;

// written by the FDM thread, read by the battery tasks
static uint16_t adcSamples[ADC_SOURCE_COUNT];

void adcInit(const struct adcConfig_s *config)
{
    UNUSED(config);
}

uint16_t adcGetValue(adcSource_e source)
{
    return (source > ADC_NONE && source < ADC_SOURCE_COUNT) ? __atomic_load_n(&adcSamples[source], __ATOMIC_RELAXED) : 0;
}

static bool rc_received = false;
static bool fdm_received = false;

static struct timespec start_time;
static double simRate = 1.0;
static sitlRateEstimator_t simRateEstimator;
static sitlPause_t simPause;
static pthread_mutex_t clockLock = PTHREAD_MUTEX_INITIALIZER;
#define SITL_FDM_TIMEOUT_US (500 * 1000)  // no FDM packet for this long: no simulator
#define SITL_RAW_OUTPUT_INTERVAL_US (50 * 1000)  // 20 Hz
static uint64_t lastFdmRealUs;
static pthread_t tcpWorker, udpWorker, udpWorkerRC;
static bool workerRunning = true;
static udpLink_t stateLink, pwmLink, pwmRawLink, rcLink;
// A lockstep simulator waits for one reply per FDM packet: keep the newest outputs until the next one
static pthread_mutex_t outputLock;
static bool fdmSinceReply;
static bool outputsWaiting;
static servo_packet pwmPktOut;
static servo_packet_raw pwmRawPktOut;
static pthread_mutex_t mainLoopLock;
static char simulator_ip[32] = "127.0.0.1";

static const char *configFilePath = NULL;

// GPX track logging for post-flight visualisation (enabled with --gpx)
static FILE *gpxTrackFile = NULL;
static bool gpxHeaderWritten = false;
static bool gpxEnabled = false;

#if ENABLE_FLIGHT_PLAN
static const char *gpxWaypointTypeName(uint8_t type)
{
    switch (type) {
    case WAYPOINT_TYPE_FLYOVER: return "FLYOVER";
    case WAYPOINT_TYPE_FLYBY:   return "FLYBY";
    case WAYPOINT_TYPE_HOLD:    return "HOLD";
    case WAYPOINT_TYPE_LAND:    return "LAND";
    default:                    return "UNKNOWN";
    }
}
#endif

static void gpxTrackOpen(void)
{
    gpxTrackFile = fopen("sitl_track.gpx", "w");
    if (gpxTrackFile) {
        fprintf(gpxTrackFile,
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<gpx version=\"1.1\" creator=\"Betaflight SITL\"\n"
            "     xmlns=\"http://www.topografix.com/GPX/1/1\">\n");

#if ENABLE_FLIGHT_PLAN
        // Flight plan waypoints as GPX points of interest
        const flightPlanConfig_t *plan = flightPlanConfig();
        for (uint8_t i = 0; i < plan->waypointCount && i < MAX_WAYPOINTS; i++) {
            const waypoint_t *wp = &plan->waypoints[i];
            fprintf(gpxTrackFile,
                "  <wpt lat=\"%.7f\" lon=\"%.7f\">\n"
                "    <ele>%.2f</ele>\n"
                "    <name>WP%d %s</name>\n"
                "  </wpt>\n",
                (double)wp->latitude / 1e7,
                (double)wp->longitude / 1e7,
                (double)wp->altitude / 100.0,
                i, gpxWaypointTypeName(wp->type));
        }
#endif

        fprintf(gpxTrackFile,
            "  <trk>\n"
            "    <name>SITL Flight Track</name>\n"
            "    <trkseg>\n");
        gpxHeaderWritten = true;
    }
}

static void gpxTrackWrite(double lat, double lon, double altM)
{
    if (!gpxTrackFile) {
        gpxTrackOpen();
    }
    if (!gpxTrackFile) {
        return;
    }
    char iso[32];
    const time_t now = time(NULL);
    struct tm tm_utc;
    gmtime_r(&now, &tm_utc);
    strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
    fprintf(gpxTrackFile,
        "      <trkpt lat=\"%.7f\" lon=\"%.7f\">\n"
        "        <ele>%.2f</ele>\n"
        "        <time>%s</time>\n"
        "      </trkpt>\n",
        lat, lon, altM, iso);
    fflush(gpxTrackFile);
}

static void gpxTrackClose(void)
{
    if (gpxTrackFile && gpxHeaderWritten) {
        fprintf(gpxTrackFile,
            "    </trkseg>\n"
            "  </trk>\n"
            "</gpx>\n");
        fclose(gpxTrackFile);
        gpxTrackFile = NULL;
        gpxHeaderWritten = false;
        printf("[SITL] GPS track written to sitl_track.gpx\n");
    }
}

#if ENABLE_SITL_LOCALHOST_ONLY
const char *sitlBindAddress = "127.0.0.1";
#else
const char *sitlBindAddress = NULL; // NULL listens on all interfaces.
#endif
int sitlPortOffset = 0; // INSTANCE_PORT_STRIDE * --instance, also used by serial_tcp.c
#define PORT_PWM_RAW    (9001 + sitlPortOffset)    // Out
#define PORT_PWM        (9002 + sitlPortOffset)    // Out
#define PORT_STATE      (9003 + sitlPortOffset)    // In
#define PORT_RC         (9004 + sitlPortOffset)    // In
#define PORT_REPLAY_CLOCK (9008 + sitlPortOffset)  // In
#define PORT_REPLAY_ACK   (9009 + sitlPortOffset)  // Out
#define INSTANCE_PORT_STRIDE 10    // UARTs use offsets 1-8, UDP uses offsets 1-9
#define INSTANCE_MAX         99

#if ENABLE_SITL_REPLAY_CLOCK
enum {
    REPLAY_ACK_TIME = 1,
    REPLAY_ACK_INPUT = 2,
};

// Only the main thread advances the clock. The test driver waits for each
// input to be processed before granting more time.
static bool replayOn;
static pthread_t replayMainThread;
static uint64_t replayWallNs;   // atomic, the main thread writes it
static uint64_t replayGrantNs;  // main thread
static udpLink_t replayCtlLink, replayAckLink;
static pthread_mutex_t replayAckLock = PTHREAD_MUTEX_INITIALIZER;

static void replayInit(void)
{
    replayMainThread = pthread_self();
    if (udpInit(&replayCtlLink, "127.0.0.1", PORT_REPLAY_CLOCK, true) != 0
        || udpInit(&replayAckLink, "127.0.0.1", PORT_REPLAY_ACK, false) != 0) {
        fprintf(stderr, "[SITL] replay: no sockets\n");
        exit(1);
    }
    printf("[SITL] replay: wall clock from UDP port %d\n", PORT_REPLAY_CLOCK);
}

static void replaySendAck(uint32_t kind, uint64_t value)
{
    const uint64_t msg[2] = { kind, value };
    pthread_mutex_lock(&replayAckLock);
    udpSend(&replayAckLink, msg, sizeof(msg));
    pthread_mutex_unlock(&replayAckLock);
}

static bool replayIsMain(void)
{
    return replayOn && pthread_equal(pthread_self(), replayMainThread);
}

static void replayAdvance(uint64_t ns, bool waitForGrant)
{
    static bool waitingForGrant;
    const uint64_t targetNs = __atomic_load_n(&replayWallNs, __ATOMIC_RELAXED) + ns;
    while (targetNs > replayGrantNs) {
        if (!waitingForGrant) {
            __atomic_store_n(&replayWallNs, replayGrantNs, __ATOMIC_RELEASE);
            replaySendAck(REPLAY_ACK_TIME, replayGrantNs);
            waitingForGrant = true;
        }

        // Leave room for an extra byte so oversized datagrams cannot look valid.
        uint64_t grant[2];
        if (udpRecv(&replayCtlLink, grant, sizeof(grant), waitForGrant ? 1000 : 0) != sizeof(grant[0])) {
            if (!waitForGrant) {
                return;
            }
            continue;
        }
        waitingForGrant = false;
        if (grant[0] > replayGrantNs) {
            replayGrantNs = grant[0];
        }
    }
    __atomic_store_n(&replayWallNs, targetNs, __ATOMIC_RELEASE);
}

void replayClockStep(bool waitForGrant)
{
    if (replayIsMain()) {
        replayAdvance(1000, waitForGrant);
    }
}

static uint64_t replayNowNs(void)
{
    return __atomic_load_n(&replayWallNs, __ATOMIC_ACQUIRE);
}
#endif

int targetParseArgs(int argc, char * argv[])
{
#ifdef _WIN32
    sitlWinInit();
#else
    // A log file or a pipe gets each line at once, also when SITL is killed later
    setvbuf(stdout, NULL, _IOLBF, 0);
#endif

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Betaflight SITL\n");
            printf("Usage: %s [options]\n", argv[0]);
            printf("Options:\n");
            printf("  --ip <address>     Simulator output IP address (default: %s)\n", simulator_ip);
            printf("  --localhost-only   Bind TCP serial and UDP inputs to 127.0.0.1\n");
#ifdef CONFIG_IN_FILE
            printf("  --config <file>    Load CLI config file, save to EEPROM, and exit\n");
#endif
            printf("  --instance <n>     Add %d * n to all UDP and TCP ports, to run multiple instances\n", INSTANCE_PORT_STRIDE);
            printf("  --gpx              Write GPS track to sitl_track.gpx\n");
#if ENABLE_SITL_REPLAY_CLOCK
            printf("  --replay-clock     Use wall time from the UDP test driver (test builds only)\n");
#endif
            printf("  --help, -h         Show this help message\n");
            exit(0);
#ifdef CONFIG_IN_FILE
        } else if (strcmp(argv[i], "--config") == 0 && i + 1 < argc) {
            configFilePath = argv[++i];
#endif
        } else if (strcmp(argv[i], "--ip") == 0 && i + 1 < argc) {
            strncpy(simulator_ip, argv[++i], sizeof(simulator_ip) - 1);
            simulator_ip[sizeof(simulator_ip) - 1] = '\0';
        } else if (strcmp(argv[i], "--localhost-only") == 0) {
            sitlBindAddress = "127.0.0.1";
        } else if (strcmp(argv[i], "--instance") == 0 && i + 1 < argc) {
            const char *arg = argv[++i];
            char *end;
            const long instance = strtol(arg, &end, 10);
            const bool isNumber = end != arg && *end == '\0';
            if (!isNumber || instance < 0 || instance > INSTANCE_MAX) {
                fprintf(stderr, "[SITL] Invalid instance: %s (must be 0 to %d)\n", arg, INSTANCE_MAX);
                exit(1);
            }
            sitlPortOffset = INSTANCE_PORT_STRIDE * instance;
        } else if (strcmp(argv[i], "--gpx") == 0) {
            gpxEnabled = true;
#if ENABLE_SITL_REPLAY_CLOCK
        } else if (strcmp(argv[i], "--replay-clock") == 0) {
            replayOn = true;
#endif
        } else {
            fprintf(stderr, "[SITL] Unknown argument: %s (use --help for usage)\n", argv[i]);
            exit(1);
        }
    }

#ifdef CONFIG_IN_FILE
    if (configFilePath) {
        FILE *fp = fopen(configFilePath, "r");
        if (!fp) {
            fprintf(stderr, "[SITL] Config file not found: %s\n", configFilePath);
            exit(1);
        }
        fclose(fp);
        printf("[SITL] Config file: %s (will load, save to EEPROM, and exit)\n", configFilePath);
    }
#endif

#if ENABLE_SITL_REPLAY_CLOCK
    if (replayOn) {
        replayInit();
    }
#endif
    printf("[SITL] The SITL will output to IP %s:%d (Gazebo) and %s:%d (RealFlightBridge)\n",
           simulator_ip, PORT_PWM, simulator_ip, PORT_PWM_RAW);
    return 0;
}

#ifdef CONFIG_IN_FILE
const char *targetGetConfigFile(void)
{
    return configFilePath;
}
#endif

int lockMainPID(void)
{
    return pthread_mutex_trylock(&mainLoopLock);
}

#define RAD2DEG (180.0 / M_PI)
#define ACC_SCALE (256 / 9.80665)
#define GYRO_SCALE (16.4)

// With outputLock held
static void sendReply(void)
{
    udpSend(&pwmLink, &pwmPktOut, sizeof(servo_packet));
    udpSend(&pwmRawLink, &pwmRawPktOut, sizeof(servo_packet_raw));
    fdmSinceReply = false;
    outputsWaiting = false;
}

// One reply for each FDM packet: now if outputs are waiting, else with the next motor update. A paused main loop
// sends nothing: reply now with the last outputs (a simulator may resend a frame until it gets one)
static void replyToFdm(bool paused)
{
    pthread_mutex_lock(&outputLock);
    if (outputsWaiting || paused) {
        sendReply();
    } else {
        fdmSinceReply = true;
    }
    pthread_mutex_unlock(&outputLock);
}

static void printPause(bool paused)
{
    printf("[SITL] simulator %s\n", paused ? "paused" : "resumed");
}

static bool sitlClockAdvance(void);

// Called with clockLock held, including on the first packet after a timeout.
static void recordFdmPacket(const fdm_packet *pkt, int size, uint64_t nowUs)
{
    UNUSED(pkt);
    UNUSED(size);
#if ENABLE_SITL_RPM
    sitlDshotReceive(&dshotSample, pkt->motor_period_us, size - (int)FDM_PACKET_SIZE_LEGACY,
        nowUs > lastFdmRealUs + SITL_FDM_TIMEOUT_US);
#endif // ENABLE_SITL_RPM
    lastFdmRealUs = nowUs;
}

static void updateState(const fdm_packet* pkt, int size)
{
    static double last_timestamp = 0; // in seconds
    static uint64_t last_realtime = 0; // in uS

    struct gyroDev_s *gyroDev = __atomic_load_n(&virtualGyroDev, __ATOMIC_ACQUIRE);
    if (gyroDev == NULL) {
        return; // SITL is still booting
    }

    const uint64_t realtime_now = micros64_real();
    if (!last_realtime || realtime_now > last_realtime + SITL_FDM_TIMEOUT_US) {
        pthread_mutex_lock(&clockLock);
        const bool resumed = sitlClockAdvance();
        recordFdmPacket(pkt, size, realtime_now);
        // A step after a long gap ends a pause
        const bool pauseChanged = last_realtime
            && sitlPauseUpdate(&simPause, pkt->timestamp - last_timestamp, (realtime_now - last_realtime) * 1e-6);
        const bool paused = simPause.paused;
        simRate = 1.0;
        pthread_mutex_unlock(&clockLock);
        if (resumed) {
            printPause(false);
        }
        if (pauseChanged) {
            printPause(paused);
        }
        last_timestamp = pkt->timestamp;
        last_realtime = realtime_now;
        sitlRateEstimatorReset(&simRateEstimator);
        replyToFdm(paused);
        return;
    }

    const double deltaSim = pkt->timestamp - last_timestamp;  // in seconds
    if (deltaSim < 0) { // don't use old packet
        return;
    }

    int16_t x,y,z;
    // See sitlAccBodyFromSim() for the frame conversion.
    double accX, accY, accZ;
    sitlAccBodyFromSim(pkt->imu_linear_acceleration_xyz, ENABLE_GAZEBO_BRIDGE, &accX, &accY, &accZ);
    x = constrain(accX * ACC_SCALE, -32767, 32767);
    y = constrain(accY * ACC_SCALE, -32767, 32767);
    z = constrain(accZ * ACC_SCALE, -32767, 32767);
    struct accDev_s *accDev = __atomic_load_n(&virtualAccDev, __ATOMIC_ACQUIRE);
    if (accDev) { // NULL while booting and with acc_hardware = NONE
        virtualAccSet(accDev, x, y, z);
    }

    // Map simulator IMU angular velocity (FRD sensor frame) onto Betaflight gyro
    // axes; see sitlGyroBodyFromSim() for the frame conversion.
    double gyroRoll, gyroPitch, gyroYaw;
    sitlGyroBodyFromSim(pkt->imu_angular_velocity_rpy, &gyroRoll, &gyroPitch, &gyroYaw);
    x = constrain(gyroRoll  * GYRO_SCALE * RAD2DEG, -32767, 32767);
    y = constrain(gyroPitch * GYRO_SCALE * RAD2DEG, -32767, 32767);
    z = constrain(gyroYaw   * GYRO_SCALE * RAD2DEG, -32767, 32767);
    virtualGyroSet(gyroDev, x, y, z);
#if ENABLE_GAZEBO_BRIDGE
    // Gazebo plugin doesn't fill pkt->pressure; derive from altitude using the
    // standard atmosphere model: P = 101325 * (1 - 2.25577e-5 * h)^5.25588
    const double altMeters = pkt->position_xyz[2];
    const int32_t pressure = (int32_t)(101325.0 * pow(1.0 - 2.25577e-5 * altMeters, 5.25588));
    virtualBaroSet(pressure, 2500);
#else
    // Legacy bridges (X-Plane, RealFlight) supply pressure directly in fdm_packet
    virtualBaroSet((int32_t)pkt->pressure, 2500);
#endif
    const voltageSensorADCConfig_t *vbat = voltageSensorADCConfig(VOLTAGE_SENSOR_ADC_VBAT);
    const uint16_t vrefMv = getVrefMv();
    __atomic_store_n(&adcSamples[ADC_BATTERY], sitlAdcVoltageSample(pkt->battery_voltage, vbat->vbatscale,
                     vbat->vbatresdivval, vbat->vbatresdivmultiplier, vrefMv), __ATOMIC_RELAXED);
    __atomic_store_n(&adcSamples[ADC_CURRENT], sitlAdcCurrentSample(pkt->battery_current,
                     currentSensorADCConfig()->scale, currentSensorADCConfig()->offset, vrefMv), __ATOMIC_RELAXED);
    // A pressure that is not a number would stay in the pitot filter
    virtualPitotSet(sitlPitotPressure(pkt->pitot_pressure), VIRTUAL_PITOT_TEMPERATURE_K);
    // Reconstruct the body-to-world (NWU) attitude quaternion from the packet.
    // Consumed by the direct-attitude path and by the virtual mag feed, which
    // must use the same rotation or mag fusion fights the fed attitude.
#if ENABLE_GAZEBO_BRIDGE
    // See sitlGazeboAttitudeQuat() for the frame conversion. The Euler display
    // and every rMat vector consumer (position estimator, mag fusion) then agree
    // at any heading.
    float att[4];
    sitlGazeboAttitudeQuat(pkt->imu_orientation_quat, att);
    const float attQw = att[0];
    const float attQx = att[1];
    const float attQy = att[2];
    const float attQz = att[3];
#else
    // Legacy bridges send the body-to-world quaternion directly
    const float attQw = pkt->imu_orientation_quat[0];
    const float attQx = pkt->imu_orientation_quat[1];
    const float attQy = pkt->imu_orientation_quat[2];
    const float attQz = pkt->imu_orientation_quat[3];
#endif

#if defined(USE_VIRTUAL_MAG)
    int16_t magSamples[3];
    if (sitlMagSamples(pkt->magnetic_field_xyz, magSamples)) {
        virtualMagSet(magSamples[0], magSamples[1], magSamples[2]);
    } else {
        // Synthetic earth field, NWU, 4096 counts: 60° inclination and 2° east
        // declination so every body component is generically nonzero
        // (compassEnabledAndCalibrated requires nonzero x, y and z). The 2°
        // heading bias is negligible against scenario tolerances; the vertical
        // component is ignored by imuCalcMagErr's horizontal projection.
        static const float fieldN = 2046.8f;
        static const float fieldW = -71.5f;
        static const float fieldU = -3547.2f;
        // v_body = R(q)^T * v_world
        const float r00 = 1.0f - 2.0f * (attQy * attQy + attQz * attQz);
        const float r01 = 2.0f * (attQx * attQy - attQw * attQz);
        const float r02 = 2.0f * (attQx * attQz + attQw * attQy);
        const float r10 = 2.0f * (attQx * attQy + attQw * attQz);
        const float r11 = 1.0f - 2.0f * (attQx * attQx + attQz * attQz);
        const float r12 = 2.0f * (attQy * attQz - attQw * attQx);
        const float r20 = 2.0f * (attQx * attQz - attQw * attQy);
        const float r21 = 2.0f * (attQy * attQz + attQw * attQx);
        const float r22 = 1.0f - 2.0f * (attQx * attQx + attQy * attQy);
        const float magX = r00 * fieldN + r10 * fieldW + r20 * fieldU;
        const float magY = r01 * fieldN + r11 * fieldW + r21 * fieldU;
        const float magZ = r02 * fieldN + r12 * fieldW + r22 * fieldU;
        virtualMagSet(lrintf(magX), lrintf(magY), lrintf(magZ));
    }
#endif

#if !defined(USE_IMU_CALC)
#if defined(SET_IMU_FROM_EULER)
    // set from Euler
    double qw = pkt->imu_orientation_quat[0];
    double qx = pkt->imu_orientation_quat[1];
    double qy = pkt->imu_orientation_quat[2];
    double qz = pkt->imu_orientation_quat[3];
    double ysqr = qy * qy;
    double xf, yf, zf;

    // roll (x-axis rotation)
    double t0 = +2.0 * (qw * qx + qy * qz);
    double t1 = +1.0 - 2.0 * (qx * qx + ysqr);
    xf = atan2(t0, t1) * RAD2DEG;

    // pitch (y-axis rotation)
    double t2 = +2.0 * (qw * qy - qz * qx);
    t2 = t2 > 1.0 ? 1.0 : t2;
    t2 = t2 < -1.0 ? -1.0 : t2;
    yf = asin(t2) * RAD2DEG; // from wiki

    // yaw (z-axis rotation)
    double t3 = +2.0 * (qw * qz + qx * qy);
    double t4 = +1.0 - 2.0 * (ysqr + qz * qz);
    zf = atan2(t3, t4) * RAD2DEG;
    imuSetAttitudeRPY(xf, -yf, zf); // yes! pitch was inverted!!
#else
    imuSetAttitudeQuat(attQw, attQx, attQy, attQz);
#endif
#endif

#if defined(USE_VIRTUAL_GPS)
    const double longitude = pkt->position_xyz[0];
    const double latitude = pkt->position_xyz[1];
    const double altitude = pkt->position_xyz[2];


#if ENABLE_GAZEBO_BRIDGE
    // Gazebo Harmonic's SphericalFromLocalPosition inverts horizontal position
    // deltas: moving East in the ENU world frame produces DECREASING longitude,
    // and moving North produces DECREASING latitude. Mirror the GPS position
    // around the initial origin to correct this 180° horizontal inversion.
    // Assumes the first FDM packet arrives while the vehicle is at its spawn
    // position; attach the simulator before starting the world to guarantee
    // this. A cleaner fix is to have the Gazebo plugin pass the world origin
    // in fdm_packet — left as a follow-up.
    static double originLat = 0, originLon = 0;
    static bool gpsOriginSet = false;
    if (!gpsOriginSet) {
        originLat = latitude;
        originLon = longitude;
        gpsOriginSet = true;
    }
    const double correctedLat = 2.0 * originLat - latitude;
    const double correctedLon = 2.0 * originLon - longitude;
#else
    const double correctedLat = latitude;
    const double correctedLon = longitude;
#endif

    const double speed = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]));
    const double speed3D = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]) + sq(pkt->velocity_xyz[2]));
    // Plugin provides ENU velocity when spherical coords configured: [0]=East, [1]=North.
    // Course = atan2(East, North) gives standard aviation bearing from North, clockwise.
    double course = atan2(pkt->velocity_xyz[0], pkt->velocity_xyz[1]) * RAD2DEG;
    if (course < 0.0) {
        course += 360.0;
    }
    // velocity_xyz is ENU: NED velN = [1], velE = [0], velD = -[2]
    // Out-of-range lat/lon is a test-harness sentinel for GPS loss: skip the
    // update so the virtual GPS goes stale. Kept as a range check because
    // -ffast-math folds isnan() to false. Real bridges send valid coordinates.
    if (fabs(latitude) <= 90.0 && fabs(longitude) <= 180.0) {
        setVirtualGPS(correctedLat, correctedLon, altitude, speed, speed3D, course,
                      pkt->velocity_xyz[1], pkt->velocity_xyz[0], -pkt->velocity_xyz[2]);
    }

    if (gpxEnabled) {
        static uint64_t lastGpxTimeUs = 0;
        if (realtime_now - lastGpxTimeUs >= 1000000) {
            lastGpxTimeUs = realtime_now;
            gpxTrackWrite(correctedLat, correctedLon, altitude);
        }
    }
#endif

#if ENABLE_SIMULATOR_IMU_SYNC
    imuSetHasNewData(deltaSim*1e6);
    imuUpdateAttitude(micros());
#endif

    const double deltaReal = (realtime_now - last_realtime) * 1e-6;
    pthread_mutex_lock(&clockLock);
    sitlClockAdvance();  // the time until now runs at the old rate
    recordFdmPacket(pkt, size, realtime_now);
    const bool pauseChanged = sitlPauseUpdate(&simPause, deltaSim, deltaReal);
    const bool paused = simPause.paused;
    sitlRateEstimatorUpdate(&simRateEstimator, deltaSim, deltaReal, &simRate);
    pthread_mutex_unlock(&clockLock);
    if (pauseChanged) {
        printPause(paused);
    }

    last_timestamp = pkt->timestamp;
    last_realtime = realtime_now;

    // Periodic status (about 1 Hz)
    static uint64_t lastDebugTimeUs = 0;
    if (realtime_now - lastDebugTimeUs >= 1000000) {
        lastDebugTimeUs = realtime_now;

        const armingDisableFlags_e flags = getArmingDisableFlags();
        if (flags) {
            printf("[SITL] t=%dms Arming disabled:", (int)millis());
            for (unsigned i = 0; i < ARMING_DISABLE_FLAGS_COUNT; i++) {
                const armingDisableFlags_e flag = (1 << i);
                if (flags & flag) {
                    printf(" %s", getArmingDisableFlagName(flag));
                }
            }
            printf("\n");
        }

#if defined(USE_GPS)
        printf("[SITL] t=%dms  spd=%.2fm/s  pos=(%d,%d)  alt=%.2fm  att=(%.1f,%.1f,%.1f)",
            (int)millis(),
            (double)gpsSol.groundSpeed * 0.01,
            gpsSol.llh.lat, gpsSol.llh.lon,
            (double)getAltitudeCm() * 0.01,
            (double)attitude.values.roll * 0.1,
            (double)attitude.values.pitch * 0.1,
            (double)attitude.values.yaw * 0.1);
        printf("\n");
#endif
    }

    replyToFdm(paused);

#if ENABLE_SIMULATOR_GYROPID_SYNC
    pthread_mutex_unlock(&mainLoopLock); // can run main loop
#endif
}

static void* udpThread(void* data)
{
    UNUSED(data);
    // One extra byte distinguishes a complete RPM packet from a truncated larger datagram.
    union {
        fdm_packet pkt;
        uint8_t bytes[sizeof(fdm_packet) + ENABLE_SITL_RPM];
    } fdm;

    while (workerRunning) {
        // Fields the packet leaves out keep these values
        fdm.pkt.battery_voltage = -1.0;
        fdm.pkt.battery_current = -1.0;
        fdm.pkt.pitot_pressure = 0.0;
        memset(fdm.pkt.magnetic_field_xyz, 0, sizeof(fdm.pkt.magnetic_field_xyz));
        const int n = udpRecv(&stateLink, fdm.bytes, sizeof(fdm.bytes), 100);
        const int sensorBytes = MIN(n, (int)FDM_PACKET_SIZE_LEGACY);
        if (sensorBytes >= (int)FDM_PACKET_SIZE_BASIC && sensorBytes % sizeof(double) == 0) {
            // Part of the field vector: not simulated
            if (n < (int)FDM_PACKET_SIZE_LEGACY) {
                memset(fdm.pkt.magnetic_field_xyz, 0, sizeof(fdm.pkt.magnetic_field_xyz));
            }
            if (!fdm_received) {
                printf("[SITL] new fdm %d t:%f from %s:%d\n", n, fdm.pkt.timestamp, inet_ntoa(stateLink.recv.sin_addr), stateLink.recv.sin_port);
                fdm_received = true;
            }
            updateState(&fdm.pkt, n);
        }
#if ENABLE_SITL_REPLAY_CLOCK
        if (replayOn && n >= 0) {
            replaySendAck(REPLAY_ACK_INPUT, PORT_STATE);
        }
#endif
    }

    printf("udpThread end!!\n");
    return NULL;
}

static int16_t linkPercent(float percent)
{
    if (!sitlIsFinite((double)percent) || percent < 0.0f) {
        return -1;
    }
    return percent > 100.0f ? 100 : (int16_t)lrintf(percent);
}

static void *udpRCThread(void *data)
{
    UNUSED(data);
    int n = 0;

    while (workerRunning) {
        // Fields the packet leaves out keep these values
        rcPkt.rssi = -1.0f;
        rcPkt.link_quality = -1.0f;
        n = udpRecv(&rcLink, &rcPkt, sizeof(rc_packet), 100);
        if (n >= (int)RC_PACKET_SIZE_BASIC && n % sizeof(float) == 0) {
            if (!rc_received) {
                printf("[SITL] new rc %d: t:%f AETR: %d %d %d %d AUX1-4: %d %d %d %d\n", n, rcPkt.timestamp,
                    rcPkt.channels[0], rcPkt.channels[1],rcPkt.channels[2],rcPkt.channels[3],
                    rcPkt.channels[4], rcPkt.channels[5],rcPkt.channels[6],rcPkt.channels[7]);

                rc_received = true;
            }
            rxUpdateUdpLinkStatus(linkPercent(rcPkt.rssi), linkPercent(rcPkt.link_quality));
            rxUpdateUdpChannels(rcPkt.channels, SIMULATOR_MAX_RC_CHANNELS);
        }
#if ENABLE_SITL_REPLAY_CLOCK
        if (replayOn && n >= 0) {
            replaySendAck(REPLAY_ACK_INPUT, PORT_RC);
        }
#endif
    }

    printf("udpRCThread end!!\n");
    return NULL;
}

static void* tcpThread(void* data)
{
    UNUSED(data);

    dyad_init();
    dyad_setTickInterval(0.2f);
    // also the longest the UARTs' output waits to be sent
    dyad_setUpdateTimeout(0.001f);

    while (workerRunning) {
        tcpDyadUpdate();
    }

    dyad_shutdown();
    printf("tcpThread end!!\n");
    return NULL;
}

// system
void systemInit(void)
{
    int ret;

    clock_gettime(CLOCK_MONOTONIC, &start_time);
    printf("[system]Init...\n");

    // Close the GPX track file cleanly on exit
    atexit(gpxTrackClose);

    SystemCoreClock = 500 * 1e6; // virtual 500MHz

    if (pthread_mutex_init(&outputLock, NULL) != 0) {
        printf("Create outputLock error!\n");
        exit(1);
    }

    if (pthread_mutex_init(&mainLoopLock, NULL) != 0) {
        printf("Create mainLoopLock error!\n");
        exit(1);
    }

    ret = pthread_create(&tcpWorker, NULL, tcpThread, NULL);
    if (ret != 0) {
        printf("Create tcpWorker error!\n");
        exit(1);
    }

    ret = udpInit(&pwmLink, simulator_ip, PORT_PWM, false);
    printf("[SITL] init PwmOut UDP link to gazebo %s:%d...%d\n", simulator_ip, PORT_PWM, ret);

    ret = udpInit(&pwmRawLink, simulator_ip, PORT_PWM_RAW, false);
    printf("[SITL] init PwmOut UDP link to RF9 %s:%d...%d\n", simulator_ip, PORT_PWM_RAW, ret);

    ret = udpInit(&stateLink, sitlBindAddress, PORT_STATE, true);
    printf("[SITL] start UDP server @%d...%d\n", PORT_STATE, ret);

    ret = udpInit(&rcLink, sitlBindAddress, PORT_RC, true);
    printf("[SITL] start UDP server for RC input @%d...%d\n", PORT_RC, ret);

    ret = pthread_create(&udpWorker, NULL, udpThread, NULL);
    if (ret != 0) {
        printf("Create udpWorker error!\n");
        exit(1);
    }

    ret = pthread_create(&udpWorkerRC, NULL, udpRCThread, NULL);
    if (ret != 0) {
        printf("Create udpRCThread error!\n");
        exit(1);
    }
}

void systemReset(void)
{
    printf("[system]Reset!\n");
    workerRunning = false;
    pthread_join(tcpWorker, NULL);
    pthread_join(udpWorker, NULL);
    exit(0);
}
void systemResetToBootloader(bootloaderRequestType_e requestType)
{
    UNUSED(requestType);

    printf("[system]ResetToBootloader!\n");
    workerRunning = false;
    pthread_join(tcpWorker, NULL);
    pthread_join(udpWorker, NULL);
    exit(0);
}

void timerInit(void)
{
    printf("[timer]Init...\n");
}

void failureMode(failureMode_e mode)
{
    printf("[failureMode]!!! %d\n", mode);
    while (1);
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    UNUSED(repeatCount);
    printf("Failure LED flash for: [failureMode]!!! %d\n", mode);
}

// Time part
// Thanks ArduPilot
uint64_t nanos64_real(void)
{
#if ENABLE_SITL_REPLAY_CLOCK
    if (replayOn) {
        return replayNowNs();
    }
#endif
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec*1e9 + ts.tv_nsec) - (start_time.tv_sec*1e9 + start_time.tv_nsec);
}

uint64_t micros64_real(void)
{
#if ENABLE_SITL_REPLAY_CLOCK
    if (replayOn) {
        return replayNowNs() / 1000;
    }
#endif
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e6*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

uint64_t millis64_real(void)
{
#if ENABLE_SITL_REPLAY_CLOCK
    if (replayOn) {
        return replayNowNs() / (1000 * 1000);
    }
#endif
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e3*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

static sitlClock_t simClock;

// The main loop and the FDM thread both use the clock: hold clockLock. Returns true when a paused simulator quit
static bool sitlClockAdvance(void)
{
    const uint64_t resumeNs = (lastFdmRealUs + SITL_FDM_TIMEOUT_US) * 1000;
    return sitlClockUpdate(&simClock, &simPause, &simRate, nanos64_real(), resumeNs);
}

static uint64_t sitlClockNs(void)
{
    pthread_mutex_lock(&clockLock);
    const bool resumed = sitlClockAdvance();
    const uint64_t ns = simClock.simNs;
    pthread_mutex_unlock(&clockLock);
    if (resumed) {
        printPause(false);
    }

    return ns;
}

uint64_t micros64(void)
{
    return sitlClockNs() / 1000;
}

uint64_t millis64(void)
{
    return sitlClockNs() / (1000 * 1000);
}

uint32_t micros(void)
{
    return micros64() & 0xFFFFFFFF;
}

uint32_t millis(void)
{
    return millis64() & 0xFFFFFFFF;
}

int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo100thMicros(int32_t clockCycles)
{
    return clockCycles;
}

uint32_t clockMicrosToCycles(uint32_t micros)
{
    return micros;
}

uint32_t getCycleCounter(void)
{
#if ENABLE_SITL_REPLAY_CLOCK
    replayClockStep(true);
#endif
    return (uint32_t) (micros64() & 0xFFFFFFFF);
}

static void microsleep(uint32_t usec)
{
#if ENABLE_SITL_REPLAY_CLOCK
    if (replayIsMain()) {
        replayAdvance(usec * 1000ULL, true);
        return;
    }
#endif
#ifdef _WIN32
    sitlWinSleepUs(usec);
#else
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = usec*1000UL;
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) ;
#endif
}

void delayMicroseconds(uint32_t us)
{
    microsleep(us / simRate);
}

void delayMicroseconds_real(uint32_t us)
{
#if ENABLE_SITL_REPLAY_CLOCK
    if (replayIsMain()) {
        replayAdvance(us * 1000ULL, true);
        return;
    }
#endif
#ifdef _WIN32
    sitlWinLoopDelayUs(us);
#else
    microsleep(us);
#endif
}

void delay(uint32_t ms)
{
    uint64_t start = millis64();

    while ((millis64() - start) < ms) {
        microsleep(1000);
    }
}

// PWM part
static pwmOutputPort_t servos[MAX_SUPPORTED_SERVOS];

// real value to send
static int16_t motorsPwm[MAX_SUPPORTED_MOTORS];
static int16_t servosPwm[MAX_SUPPORTED_SERVOS];
static int16_t idlePulse;

void servoDevInit(const servoDevConfig_t *servoConfig)
{
    printf("[SITL] Init servos num %d rate %d center %d\n", MAX_SUPPORTED_SERVOS,
           servoConfig->servoPwmRate, servoConfig->servoCenterPulse);
    for (uint8_t servoIndex = 0; servoIndex < MAX_SUPPORTED_SERVOS; servoIndex++) {
        servos[servoIndex].enabled = true;
    }
}

pwmOutputPort_t *pwmGetMotors(void)
{
    return pwmMotors;
}

static float pwmConvertFromExternal(uint16_t externalValue)
{
    return (float)externalValue;
}

static uint16_t pwmConvertToExternal(float motorValue)
{
    return (uint16_t)motorValue;
}

static void pwmDisableMotors(void)
{
    // NOOP
}

static void pwmWriteMotor(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_MOTORS) {
        motorsPwm[index] = value - idlePulse;
    }

    if (index < pwmRawPkt.motorCount) {
        pwmRawPkt.pwm_output_raw[index] = value;
    }
}

static void pwmWriteMotorInt(uint8_t index, uint16_t value)
{
    pwmWriteMotor(index, (float)value);
}

static void pwmShutdownPulsesForAllMotors(void)
{
    // NOOP
}

#if ENABLE_SITL_RPM
bool useDshotTelemetry;
dshotTelemetryCycleCounters_t dshotDMAHandlerCycleCounters;

static void setDshotTelemetryActive(bool active, bool reset)
{
    if (useDshotTelemetry != active || (active && reset)) {
        useDshotTelemetry = active;
        dshotCleanTelemetryData();
        memset(dshotTelemetryQuality, 0, sizeof(dshotTelemetryQuality));
        for (unsigned i = 0; i < dshotMotorCount; i++) {
            DEBUG_SET(DEBUG_RPM_FILTER, i, 0);  //!< [index:0..7] Motor {1|2|3|4|5|6|7|8} Frequency [unit:Hz]
            DEBUG_SET(DEBUG_DSHOT_RPM_TELEMETRY, i, 0);  //!< [index:0..7] Motor {1|2|3|4|5|6|7|8} [unit:100eRPM]
            DEBUG_SET(DEBUG_DSHOT_RPM_ERRORS, i, 0);  //!< [index:0..7] Motor {1|2|3|4|5|6|7|8} Invalid [unit:0.01%]
        }
        initDshotTelemetry(gyro.targetLooptime);
        rpmFilterInit(rpmFilterConfig(), gyro.targetLooptime);
    }
}
#endif // ENABLE_SITL_RPM

static void sendMotorPackets(void)
{
    const uint64_t nowUs = micros64_real();
    pthread_mutex_lock(&clockLock);
    const bool noSimulator = !lastFdmRealUs || nowUs > lastFdmRealUs + SITL_FDM_TIMEOUT_US;
    pthread_mutex_unlock(&clockLock);

#if ENABLE_SITL_RPM
    if (noSimulator) {
        setDshotTelemetryActive(false, false);
    }
#endif // ENABLE_SITL_RPM

    pthread_mutex_lock(&outputLock);
    pwmPktOut = pwmPkt;
    pwmRawPktOut = pwmRawPkt;
    if (fdmSinceReply) {
        sendReply();
    } else {
        outputsWaiting = true;
        // Without FDM packets, send the raw outputs at 20 Hz: RealFlightBridge waits for them before its first FDM packet
        static uint64_t lastRawUs;
        if (noSimulator && nowUs >= lastRawUs + SITL_RAW_OUTPUT_INTERVAL_US) {
            udpSend(&pwmRawLink, &pwmRawPktOut, sizeof(servo_packet_raw));
            lastRawUs = nowUs;
        }
    }
    pthread_mutex_unlock(&outputLock);
}

static void pwmCompleteMotorUpdate(void)
{
    // send to simulator
    // for gazebo8 ArduCopterPlugin remap, normal range = [0.0, 1.0], 3D rang = [-1.0, 1.0]

    double outScale = 1000.0;
    if (featureIsEnabled(FEATURE_3D)) {
        outScale = 500.0;
    }

    for (int i = 0; i < 4; i++) {
        pwmPkt.motor_speed[i] = motorsPwm[i] / outScale;
    }

    sendMotorPackets();
}

void servoWrite(uint8_t index, float value)
{
    servosPwm[index] = value;
    if (index + pwmRawPkt.motorCount < SIMULATOR_MAX_PWM_CHANNELS) {
        // In pwmRawPkt, we put servo right after the motors.
        pwmRawPkt.pwm_output_raw[index + pwmRawPkt.motorCount] = value;
    }
}

static const motorVTable_t vTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = pwmConvertFromExternal,
    .convertMotorToExternal = pwmConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .decodeTelemetry = motorDecodeTelemetryNull,
    .write = pwmWriteMotor,
    .writeInt = pwmWriteMotorInt,
    .updateComplete = pwmCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = NULL,
    .isMotorIdle = NULL,
    .getMotorIO = NULL,
};

bool motorPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig, uint16_t _idlePulse)
{
    UNUSED(motorConfig);

    if (!device) {
        return false;
    }

    pwmMotorCount = device->count;
    device->vTable = &vTable;

    printf("Initialized motor count %d\n", pwmMotorCount);
    pwmRawPkt.motorCount = pwmMotorCount;

    idlePulse = _idlePulse;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    return true;
}

#ifdef USE_DSHOT
static uint16_t dshotValues[MAX_SUPPORTED_MOTORS];
static bool dshotReversed[MAX_SUPPORTED_MOTORS];

static void dshotWriteMotorInt(uint8_t index, uint16_t value)
{
    if (index >= pwmMotorCount || index >= MAX_SUPPORTED_MOTORS) {
        return;
    }

    if (dshotCommandIsProcessing()) {
        value = dshotCommandGetCurrent(index);
    }
    dshotValues[index] = value;
}

static void dshotWriteMotor(uint8_t index, float value)
{
    dshotWriteMotorInt(index, lrintf(value));
}

static bool dshotIsMotorIdle(unsigned index)
{
    return index >= MAX_SUPPORTED_MOTORS || dshotValues[index] == DSHOT_CMD_MOTOR_STOP;
}

static void dshotRequestTelemetry(unsigned index)
{
    UNUSED(index);
}

static void dshotCompleteMotorUpdate(void)
{
    // As the hardware DShot drivers: skip the update while a queued command waits for its output window
    if (dshotCommandQueueEmpty() || dshotCommandOutputIsEnabled(dshotMotorCount)) {
        const bool is3D = featureIsEnabled(FEATURE_3D);
        for (unsigned i = 0; i < pwmMotorCount && i < MAX_SUPPORTED_MOTORS; i++) {
            const float speed = sitlDshotMotorSpeed(dshotValues[i], is3D, &dshotReversed[i]);
            if (i < ARRAYLEN(pwmPkt.motor_speed)) {
                pwmPkt.motor_speed[i] = speed;
            }
            if (i < ARRAYLEN(pwmRawPkt.pwm_output_raw)) {
                pwmRawPkt.pwm_output_raw[i] = dshotConvertToExternal(dshotValues[i]);
            }
        }
    }

    sendMotorPackets();
}

#if ENABLE_SITL_RPM
static bool dshotDecodeTelemetry(void)
{
    if (!dshotBidir) {
        return false;
    }

    pthread_mutex_lock(&clockLock);
    const sitlDshotSample_t sample = dshotSample;
    dshotSample = (sitlDshotSample_t){0};
    pthread_mutex_unlock(&clockLock);
    if (sample.pending) {
        // A legacy sender supplies no telemetry. Do not require it for arming.
        setDshotTelemetryActive(sample.motorCount && sample.motorCount >= dshotMotorCount, sample.reset);
    }
    if (!useDshotTelemetry) {
        return false;
    }

    const timeMs_t now = millis();
    for (unsigned i = 0; i < dshotMotorCount; i++) {
        const uint16_t period = sample.period[i];
        if (!period) {
            continue; // No ESC reply.
        }
        updateDshotTelemetryQuality(&dshotTelemetryQuality[i], true, now);
        dshotTelemetryState.readCount++;
        dshotTelemetryState.motorState[i].rawValue = period;
    }
    // The motor frequency filters run at the loop rate, even between ESC replies.
    dshotTelemetryState.rawValueState = DSHOT_RAW_VALUE_STATE_NOT_PROCESSED;
    return true;
}
#endif // ENABLE_SITL_RPM

static const motorVTable_t dshotVTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = dshotConvertFromExternal,
    .convertMotorToExternal = dshotConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
#if ENABLE_SITL_RPM
    .decodeTelemetry = dshotDecodeTelemetry,
#endif // ENABLE_SITL_RPM
    .write = dshotWriteMotor,
    .writeInt = dshotWriteMotorInt,
    .updateComplete = dshotCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = dshotRequestTelemetry,
    .isMotorIdle = dshotIsMotorIdle,
    .getMotorIO = NULL,
};

bool dshotPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig)
{
    UNUSED(motorConfig);

    if (!device) {
        return false;
    }

    pwmMotorCount = device->count;
    dshotMotorCount = device->count;
#if ENABLE_SITL_RPM
    dshotBidir = motorConfig->useDshotTelemetry && dshotMotorCount <= SITL_DSHOT_MOTORS;
#endif // ENABLE_SITL_RPM
    device->vTable = &dshotVTable;

    printf("Initialized DShot motor count %d\n", pwmMotorCount);
    pwmRawPkt.motorCount = pwmMotorCount;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    return true;
}
#endif

// stack part
char _estack;
char _Min_Stack_Size;

// virtual EEPROM
static FILE *eepromFd = NULL;

#if ENABLE_EEPROM_GROUP_RECOVERY
void reportEEPROMReset(configResetReason_e reason)
{
    printf("[CONFIG] all settings set to defaults: %s\n",
        reason == CONFIG_RESET_EMPTY || reason == CONFIG_RESET_CORRUPT ? "no valid stored configuration (new or damaged file)"
        : reason == CONFIG_RESET_VERSION ? "stored by another EEPROM version"
        : "stored for another board");
}

void reportEEPROMGroupReset(const pgRegistry_t *reg, uint8_t version, uint16_t size)
{
    printf("[CONFIG] group %d reset to defaults (stored version %d size %d, this build version %d size %d)\n",
        pgN(reg), version, size, pgVersion(reg), (int)pgSize(reg));
}

void reportEEPROMGroupMissing(uint16_t pgn)
{
    printf("[CONFIG] group %d set to defaults (not stored)\n", pgn);
}
#endif

bool loadEEPROMFromFile(void)
{
    if (eepromFd != NULL) {
        fprintf(stderr, "[FLASH_Unlock] eepromFd != NULL\n");
        return false;
    }

    // open or create
    eepromFd = fopen(EEPROM_FILENAME, "rb+");
    if (eepromFd != NULL) {
        // obtain file size:
        fseek(eepromFd, 0, SEEK_END);
        size_t lSize = ftell(eepromFd);
        rewind(eepromFd);

        size_t n = fread(eepromData, 1, sizeof(eepromData), eepromFd);
        if (n == lSize) {
            printf("[FLASH_Unlock] loaded '%s', size = %lu / %lu\n", EEPROM_FILENAME,
                   (unsigned long)lSize, (unsigned long)sizeof(eepromData));
        } else {
            fprintf(stderr, "[FLASH_Unlock] failed to load '%s'\n", EEPROM_FILENAME);
            return false;
        }
    } else {
        printf("[FLASH_Unlock] created '%s', size = %lu\n", EEPROM_FILENAME, (unsigned long)sizeof(eepromData));
        if ((eepromFd = fopen(EEPROM_FILENAME, "wb+")) == NULL) {
            fprintf(stderr, "[FLASH_Unlock] failed to create '%s'\n", EEPROM_FILENAME);
            return false;
        }

        if (fwrite(eepromData, sizeof(eepromData), 1, eepromFd) != 1) {
            fprintf(stderr, "[FLASH_Unlock] write failed: %s\n", strerror(errno));
            return false;
        }
    }
    return true;
}

void configUnlock(void)
{
    loadEEPROMFromFile();
}

configStreamerResult_e configLock(void)
{
    if (eepromFd == NULL) {
        fprintf(stderr, "[FLASH_Lock] eeprom is not unlocked\n");
        return CONFIG_RESULT_FAILURE;
    }

    const bool writeOk = fseek(eepromFd, 0, SEEK_SET) == 0 &&
        fwrite(eepromData, 1, sizeof(eepromData), eepromFd) == sizeof(eepromData);
    const int closeResult = fclose(eepromFd);
    eepromFd = NULL;

    if (!writeOk || closeResult != 0) {
        fprintf(stderr, "[FLASH_Lock] failed to save '%s'\n", EEPROM_FILENAME);
        return CONFIG_RESULT_FAILURE;
    }

    printf("[FLASH_Lock] saved '%s'\n", EEPROM_FILENAME);
    return CONFIG_RESULT_SUCCESS;
}

configStreamerResult_e configWriteWord(uintptr_t address, config_streamer_buffer_type_t *buffer)
{
    STATIC_ASSERT(CONFIG_STREAMER_BUFFER_SIZE == sizeof(uint32_t), "CONFIG_STREAMER_BUFFER_SIZE does not match written size");

    if ((address >= (uintptr_t)eepromData) && (address + sizeof(uint32_t) <= (uintptr_t)ARRAYEND(eepromData))) {
        memcpy((void*)address, buffer, sizeof(config_streamer_buffer_type_t));
        printf("[FLASH_ProgramWord]%p = %08x\n", (void*)address, *((uint32_t*)address));
    } else {
        printf("[FLASH_ProgramWord]%p out of range!\n", (void*)address);
    }
    return CONFIG_RESULT_SUCCESS;
}

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    UNUSED(io);
    UNUSED(cfg);
    printf("IOConfigGPIO\n");
}

void spektrumBind(rxConfig_t *rxConfig)
{
    UNUSED(rxConfig);
    printf("spektrumBind\n");
}

void debugInit(void)
{
    printf("debugInit\n");
}

void unusedPinsInit(void)
{
    printf("unusedPinsInit\n");
}

void IOHi(IO_t io)
{
    UNUSED(io);
}

void IOLo(IO_t io)
{
    UNUSED(io);
}

void IOInitGlobal(void)
{
    // NOOP
}

IO_t IOGetByTag(ioTag_t tag)
{
    UNUSED(tag);
    return NULL;
}

bool usbCableIsInserted(void)
{
    return false;
}

bool usbCableIsActive(void)
{
    return false;
}

void EXTIInit(void)
{
    // NOOP
}

void uartPinConfigure(const serialPinConfig_t *pSerialPinConfig)
{
    UNUSED(pSerialPinConfig);
}
