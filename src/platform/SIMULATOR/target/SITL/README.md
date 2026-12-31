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

UARTx will bind on `tcp://127.0.0.1:576x` when port been open.

For QGroundControl, run `set telemetry_1_uart = UART2` and `set telemetry_1_protocol = MAVLINK` in the CLI, save, restart SITL (`save` exits it), then add a TCP link to `127.0.0.1:5762` in QGroundControl.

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

`eeprom.bin`, size 8192 Byte, is for config saving.
size can be changed in `src/platform/SITL/link/SITL.ld` >> `__FLASH_CONFIG_Size`
