## SITL in gazebo 8 with ArduCopterPlugin
SITL (software in the loop) simulator allows you to run betaflight/cleanflight without any hardware.
Currently only tested on Ubuntu 16.04, x86_64, gcc (Ubuntu 5.4.0-6ubuntu1~16.04.4) 5.4.0 20160609.

### install gazebo 8
see here: [Installation](http://gazebosim.org/tutorials?cat=install)

### copy & modify world
for Ubunutu 16.04:
`cp /usr/share/gazebo-8/worlds/iris_arducopter_demo.world .`

change `real_time_update_rate` in `iris_arducopter_demo.world`:
`<real_time_update_rate>0</real_time_update_rate>`
to
`<real_time_update_rate>100</real_time_update_rate>`
***this suggest set to non-zero***

`100` mean what speed your computer should run in (Hz).
Faster computer can set to a higher rate.
see [here](http://gazebosim.org/tutorials?tut=modifying_world&cat=build_world#PhysicsProperties) for detail.
`max_step_size` should NOT higher than `0.0025` as I tested.
smaller mean more accurate, but need higher speed CPU to run as realtime.

### build betaflight
run `make TARGET=SITL`

#### Windows
Build with MinGW-w64 (POSIX threads), from Linux or WSL:
```
sudo apt install gcc-mingw-w64-x86-64-posix
make TARGET=SITL SITL_CROSS_PREFIX=x86_64-w64-mingw32-
```
or in an MSYS2 UCRT64 shell (`pacman -S make git python openssl mingw-w64-ucrt-x86_64-gcc`): `make TARGET=SITL`.

Run `obj/betaflight_<version>_SITL.exe --ip 127.0.0.1` (static, no DLLs needed).

### Optional motor RPM

Build with `make TARGET=SITL OPTIONS=ENABLE_SITL_RPM=1`. Run in a separate directory.
The extra filter settings can cause SITL to reset an older `eeprom.bin`.
Select DShot, set `dshot_bidir = ON` and set `motor_poles` to match the simulated motors.

Append four or eight 32-bit floats to the 192-byte FDM packet (208 or 224 bytes total).
Use eight slots for more than four motors and pad unused slots with NaN.
Each value is the time in microseconds for one electrical revolution, in motor order.
For example, a 14-pole motor at 6,000 RPM
makes 700 electrical revolutions per second. Send `1000000 / 700` (about 1,429 microseconds).
SITL encodes the periods for the bidirectional DShot decoder.

Send zero for a stopped motor and NaN for a missing reading. Each motor needs a valid
reading before arming. Telemetry only activates when the packet covers all configured motors.
Existing senders can keep their current packets. MSP motor settings report the configured value
even when no simulator is connected.

### settings
to avoid simulation speed slow down, suggest to set some settings belows:

In `configuration` page:

1. `ESC/Motor`: `PWM`, disable `Motor PWM speed Sparted from PID speed`
2. `PID loop frequency` as high as it can.

### start and run
1. start betaflight: `./obj/main/betaflight_SITL.elf`
2. start gazebo: `gazebo --verbose ./iris_arducopter_demo.world`
4. connect your transmitter and fly/test, I used a app to send `MSP_SET_RAW_RC`, code available [here](https://github.com/cs8425/msp-controller).

### note
betaflight	->	gazebo	`udp://127.0.0.1:9002`
gazebo	->	betaflight	`udp://127.0.0.1:9003`

By default, SITL listens on all interfaces for TCP serial connections (including MSP) and UDP state and RC input.
Use `--localhost-only` to bind these listeners to `127.0.0.1` on Linux or Windows.
To make this the default, build with `make TARGET=SITL OPTIONS=ENABLE_SITL_LOCALHOST_ONLY=1`.
`--ip` sets the destination for simulator output.
`--instance n` adds `10 * n` to each port, including UART1 on TCP port `5761` and UDP ports `9003` (state) and `9004` (RC).

For QGroundControl, run `set telemetry_1_uart = UART2` and `set telemetry_1_protocol = MAVLINK` in the CLI, save, restart SITL (`save` exits it), then add a TCP link to `127.0.0.1:5762` in QGroundControl.

The virtual Blackbox device writes logs in the working directory. Numbering starts after the highest visible log, wraps at 99999 and skips existing files.
A separate thread writes the data. If a disk operation fails or the 1 MiB queue fills, SITL reports the error and stops logging until restart.
Normal exit drains the queue. Forcing the process to stop can lose pending data.

SITL saves settings to `eeprom.bin` in the working directory. Use a separate directory per instance.
Back up the file before changing builds. SITL keeps compatible groups and rewrites the file with defaults for missing or incompatible groups. The console prints the number of each of those groups (listed in `src/main/pg/pg_ids.h`) and says why when it resets the full configuration.
When SITL rewrites `eeprom.bin`, it silently drops groups that the current build does not include.
A corrupt file, a different EEPROM version or a different board identifier resets the full configuration.
If the system group is missing or incompatible, SITL cannot check the board identifier and keeps the other compatible groups.

### Test clock replay
Build with `OPTIONS=ENABLE_SITL_REPLAY_CLOCK=1` and run with `--replay-clock` to let a local test script control time.
SITL starts at zero. Send the next absolute time in nanoseconds (one native-endian uint64) to localhost UDP port 9008.
SITL replies on localhost port 9009 with two uint64 values, either (1, time reached) or (2, input port).
Wait for the clock to stop, send one state or RC packet at a time and wait for its acknowledgement before advancing time.
An acknowledgement confirms receipt only. SITL ignores sensor values before the gyro is ready and at replay time zero.
After startup, advance the replay clock by at least one microsecond and send a state packet to establish timing.
Send the next state packet within 500 ms to apply sensor values. After a longer gap, the first packet sets timing again.
`--instance n` adds `10 * n` to both ports.
The Blackbox writer opens the file in a separate thread, so the first logged frame can differ between runs.

### OSD
Build with `OPTIONS=ENABLE_SITL_OSD=1` to send the OSD over MSP DisplayPort. Example for UART2 (`tcp://127.0.0.1:5762`):
```
serial 1 1 115200 57600 0 115200
feature OSD
set osd_displayport_device = MSP
set osd_uart = UART2
set vcd_video_system = HD
save
```

### Turtle mode
SITL emulates a DShot ESC that obeys the spin direction commands. PWM stays the default; to use turtle mode:
```
set motor_pwm_protocol = DSHOT600
save
```
