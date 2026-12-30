# Rovah Arm Controller Firmware

ESP32 firmware that reads the arm controller's seven AS5600 magnetic encoders through a TCA9548A I2C multiplexer and prints their values over USB serial. The rover dashboard reads those values and forwards them to the rover.

## How the values reach ROS 2

![Data flow from the seven encoders through the ESP32, the dashboard on the laptop and the rover API to two ROS 2 topics](notes/architecture.png)

1. Each AS5600 encoder measures one joint as a raw count from 0 to 4095. All seven share the same I2C address, so the TCA9548A multiplexer connects them to the ESP32 one at a time.
2. The ESP32 adds the joint names and prints one line per reading over USB.
3. The dashboard reads the line in Chrome, rejects damaged ones, converts counts to degrees and shows them.
4. With **Send to rover** on, the dashboard sends the newest reading to the rover API over HTTP.
5. The rover API checks the values and publishes them through rosbridge as `/arm_encoder/joint_angles` and `/arm_encoder/joint_values`.

These topics do not move the arm. The editable diagram is [notes/figure_sources/architecture.drawio](notes/figure_sources/architecture.drawio).

No micro-ROS agent is needed. The older micro-ROS mode is still in the code, see [Using micro-ROS instead](#using-micro-ros-instead).

## Quick commands

Run these from this directory. If `pio` is not found, use `~/.platformio/penv/bin/pio`.

| I want to | Command |
| --- | --- |
| Upload the normal firmware (dashboard lines) | `pio run -e esp32dev -t upload --upload-port /dev/ttyUSB0` |
| Upload the readable table | `pio run -e debug -t upload --upload-port /dev/ttyUSB0` |
| See the serial output of either one | `pio device monitor -p /dev/ttyUSB0 -b 115200` |
| Check the port name | `ls /dev/ttyUSB*` |
| See which program is using the port | `fuser -v /dev/ttyUSB0` |

Press Ctrl+C to stop the monitor. Only one program can use the port at a time, so close the monitor before uploading or connecting from the dashboard.

## Hardware

- ESP32 Dev Module
- TCA9548A multiplexer at `0x70`
- Seven AS5600 encoders, all at `0x36`, each on its own multiplexer channel
- SDA: GPIO 21 | SCL: GPIO 22 | Status LED: GPIO 2 (micro-ROS mode only)

## Joint mapping

The encoders are on multiplexer channels **1 to 7**. Nothing is connected to channel 0.

| Position in the output | MUX channel | Joint |
| --- | --- | --- |
| 0 | 1 | `base` |
| 1 | 2 | `joint_5` |
| 2 | 3 | `joint_3` |
| 3 | 4 | `joint_4` |
| 4 | 5 | `joint_2` |
| 5 | 6 | `trigger` |
| 6 | 7 | `joint_1` |

### Changing the mapping

Edit the `ENCODERS` table in [src/main.cpp](src/main.cpp) and upload the firmware:

```cpp
const EncoderConfig ENCODERS[NUM_CHANNELS] = {
    {"base", 1},    {"joint_5", 2}, {"joint_3", 3}, {"joint_4", 4},
    {"joint_2", 5}, {"trigger", 6}, {"joint_1", 7}};
```

Each entry is a joint name and its multiplexer channel. This is the only place to change: the dashboard and rover API use the names sent from here. Use letters, digits and underscores in names.

A scan confirmed that channels 1 to 7 each have a working encoder. The joint names have not been checked by moving the arm yet. To check them, move one joint at a time and see which value changes, either in the table or with **Mark position** in the dashboard.

## Serial output for the dashboard

This is the default. It prints one line per reading at 115200 baud, about 46 times a second:

```
ENC,<seq>,<millis>,<magnet mask>,<name>=<raw>,...*<checksum>
ENC,2223,47834,127,base=1860,joint_5=2724,joint_3=1515,joint_4=206,joint_2=2503,trigger=3685,joint_1=492*02
```

| Part | Example | Meaning |
| --- | --- | --- |
| `ENC` | `ENC` | Marks an encoder line |
| `seq` | `2223` | Reading number. Starts from 0 when the ESP32 restarts |
| `millis` | `47834` | Milliseconds since the ESP32 started |
| `magnet mask` | `127` | One bit per joint, in the output order above. `127` means all seven see their magnet, `126` means all except `base` |
| `name=raw` | `base=1860` | Joint name and its raw 12-bit count, 0-4095. `-1` means that encoder did not answer |
| `checksum` | `02` | XOR of every character before `*`, as two hex digits. Used to reject damaged lines |

To get degrees, use `raw * 360 / 4096`. For example, `1860` is about 163.5 degrees.

These are absolute encoder angles with no zero offsets, so a joint at its home position may not read 0. Values jump between 4095 and 0 when an encoder passes its zero point.

Opening the serial port usually restarts the ESP32, so some startup text appears first. The dashboard ignores it.

## Readable table for debugging

The `debug` environment prints joint names and degrees every 500 ms instead:

```sh
pio run -e debug -t upload --upload-port /dev/ttyUSB0
pio device monitor -p /dev/ttyUSB0 -b 115200
```

```
ENCODER STATUS @ 3648 ms  (7/7 connected)
--------------------------------------------------------------------------------
 Joint      | Values                | Change      | Channel | SD/SC
--------------------------------------------------------------------------------
 base       | Deg:  167.8  Mag: OK  | NO          | CH1     | SD1/SC1
 joint_5    | Deg:  238.5  Mag: OK  | NO          | CH2     | SD2/SC2
 joint_3    | Deg:  133.2  Mag: OK  | NO          | CH3     | SD3/SC3
 ...
```

| Column | Meaning |
| --- | --- |
| `Deg` | Angle in degrees, or `NOT CONNECTED` if the encoder did not answer |
| `Mag` | `OK` if the encoder sees its magnet |
| `Change` | Raw counts moved since the last table, such as `YES (+12)` |
| `Channel`, `SD/SC` | Multiplexer channel and the pins it uses |

The dashboard cannot read the table. Switch back before using it:

```sh
pio run -e esp32dev -t upload --upload-port /dev/ttyUSB0
```

## What is sent to the rover

1. Plug the ESP32 into the computer showing the dashboard and open `http://localhost:5173` in Chrome.
2. In the **Arm encoder** panel, click **Connect encoder** and pick the CP2102 device.
3. Turn on **Send to rover**. It is off by default.

The dashboard sends the newest reading about 20 times a second, as a `POST` to `http://<rover>:6767/api/arm/arm_encoder_joints`:

```json
{
  "joints": [
    { "name": "base", "angle": 167.783203125, "raw": 1909 },
    { "name": "joint_5", "angle": 238.53515625, "raw": 2714 },
    { "name": "joint_3", "angle": 133.154296875, "raw": 1515 },
    { "name": "joint_4", "angle": 23.115234375, "raw": 263 },
    { "name": "joint_2", "angle": 211.640625, "raw": 2408 },
    { "name": "trigger", "angle": 293.466796875, "raw": 3339 },
    { "name": "joint_1", "angle": 6.50390625, "raw": 74 }
  ]
}
```

`angle` is in degrees. Both values are `null` if the encoder did not answer or does not see its magnet.

The rover API publishes them to ROS 2:

| Topic | Message | Data |
| --- | --- | --- |
| `/arm_encoder/joint_angles` | `sensor_msgs/msg/JointState` | Joint names and angles in degrees |
| `/arm_encoder/joint_values` | `sensor_msgs/msg/JointState` | Joint names and raw counts |

Joints without a valid reading are left out of both.

To see them on the rover:

```sh
ros2 topic echo /arm_encoder/joint_angles
ros2 topic echo /arm_encoder/joint_values
```

These topics do not move the arm. The arm firmware listens to `arm/target`.

The dashboard and API parts are on the `arm_encoder` branches of `rover_ui` and `RoverAPI_Endpoint`. The rover needs that API version before it accepts these requests.

## Troubleshooting

| Problem | What to check |
| --- | --- |
| Port busy or upload fails | Another program has the port. Find it with `fuser -v /dev/ttyUSB0`, then close it |
| One encoder shows `-1` or `NOT CONNECTED` | Its power, SDA and SCL wires, and its channel in the `ENCODERS` table |
| All encoders show `-1` | The multiplexer's power, and GPIO 21 and 22 |
| `Mag: NO` | The magnet is missing, too far away or off-centre |
| Not sure which channel an encoder is on | Upload [test/muxscan.cpp](test/muxscan.cpp) in place of `src/main.cpp`. It scans all eight channels |

## Using micro-ROS instead

Set `USE_MICROROS` to `1` in [src/main.cpp](src/main.cpp) and upload the `esp32dev` environment. The ESP32 then uses the USB port for a micro-ROS agent, and the dashboard cannot read it.

Node: `arm_encoder_node`, publishing at up to 50 Hz.

| Topic | Message | Data |
| --- | --- | --- |
| `/arm_control/joint_raw` | `std_msgs/msg/Int32MultiArray` | Raw counts, `-1` if an encoder did not answer |
| `/arm_control/joint_states` | `sensor_msgs/msg/JointState` | Joint names and angles in degrees, NaN if an encoder did not answer |

Standard ROS joint positions use radians, but this project uses degrees. The LED blinks while waiting for the agent and stays on while connected. This mode builds, but has not been run since the encoder reading code changed.

## Files

- `src/main.cpp`: active firmware
- `platformio.ini`: board and build configuration
- `notes/`: working notes and reference images
- `test/`: earlier sketches and hardware diagnostics
