# Arduino setup

Orion-Nav V2 uses two controllers. Upload the main sketch to the 38-pin ESP32 Dev Module and the speaker sketch to the Seeed Studio XIAO ESP32-C3.

| Sketch | Board | Purpose |
| --- | --- | --- |
| `AutonomousRobot/AutonomousRobot.ino` | ESP32 Dev Module, classic ESP32 | Motor control, wheel encoders, MPU6050, LiDAR, battery measurement, OLED and Wi-Fi setup. |
| `OrionVoiceC3/OrionVoiceC3.ino` | Seeed Studio XIAO ESP32-C3 | Receives Wi-Fi configuration from the main board and plays startup sounds and speech through the MAX98357A. |

Read the [hardware connection guide](../docs/Orion_Nav_V2_Hardware_Connections.md) before connecting or powering the boards. Follow its USB/external-power instructions during programming. Keep the wheels clear of the floor for initial motor tests.

## 1. Install the board package

Versions recorded from the project maintainer's Arduino installation:

| Package or library | Publisher | Version |
| --- | --- | --- |
| esp32 board package | Espressif Systems | **4.0.0** |
| WiFiManager | tzapu | **2.0.17** |
| U8g2 | oliver | **2.36.19** |

Use these versions when reproducing the project. These identify the development environment; different package versions may require changes to the code or board settings.

1. Install [Arduino IDE](https://www.arduino.cc/en/software/).
2. Open **File → Preferences**.
3. Add the following official Espressif URL to **Additional Boards Manager URLs**, preserving any other entries:

   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```

4. Open **Tools → Board → Boards Manager** and search for `esp32`.
5. Select **esp32 by Espressif Systems**, choose **4.0.0** from its version selector and install it.
6. Restart Arduino IDE if requested.

See [Espressif's installation instructions](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) for platform setup.

## 2. Install the libraries

Open **Tools → Manage Libraries** and install:

1. **WiFiManager by tzapu**, version **2.0.17**.
2. **U8g2 by oliver**, version **2.36.19**.

Both are used by the main ESP32 sketch. The XIAO sketch uses the ESP32 core's built-in Wi-Fi, Preferences and I2S support; it does not need a separate audio-player library.

`Wire`, `WiFi`, `WiFiUdp` and the ESP-IDF headers are supplied by the ESP32 board package. The MPU6050 is accessed directly over I2C, and LiDAR packets are decoded in the sketch, so a separate MPU6050 or LDROBOT Arduino library is not required.

## 3. Keep the sketch folders intact

Download and extract the complete repository, or clone it. Open each `.ino` from its own folder:

```text
arduino_esp32_codes/
    AutonomousRobot/
        AutonomousRobot.ino
        ...supporting .cpp and .h files
    OrionVoiceC3/
        OrionVoiceC3.ino
        ...supporting .cpp and .h files
```

The folder name must match its main `.ino` filename. Do not copy just the `.ino` into an empty sketch: its supporting files are required.

Keep `VoiceLinkProtocol.h` identical in both folders. Keep `ReadySoundData.h` in the XIAO folder; it contains both startup audio clips. No SD card or separately loaded sound file is needed for startup playback.

## 4. Check hardware configuration

For the original chassis and wiring, start with the supplied configuration. For a different build, review these values before driving:

| File | Configuration |
| --- | --- |
| `AutonomousRobot/RobotConfig.h` | Motor/encoder pins, wheel diameter, track width, encoder counts, battery divider, calibration multiplier, OLED type and touch-reset pin. |
| `AutonomousRobot/PIDConfig.h` | Wheel-speed PID gains and output limits. |
| `AutonomousRobot/SpeedController.cpp` | Motor RPM/PWM calibration tables, acceleration/deceleration limits and target speed limit. |
| `AutonomousRobot/IMU.cpp` | MPU6050 address and I2C pins. |
| `AutonomousRobot/LiDAR.cpp` | LiDAR UART RX pin and baud rate. |
| `AutonomousRobot/VoiceCompanion.cpp` | Main-board UART pins for the XIAO link. |
| `OrionVoiceC3/OrionVoiceC3.ino` | XIAO UART pins for the main-board link. |
| `OrionVoiceC3/WifiAudio.cpp` | I2S speaker pins, audio protocol and startup playback settings. |

The original values are 34 mm wheel diameter, 123 mm wheel-centre track width, and 1053/1054 left/right encoder counts per wheel revolution using channel-A rising-edge counting. Keep corresponding geometry values in Python `config.py` consistent with the robot.

Wi-Fi is configured through the main board's WiFiManager portal. Do not put your home Wi-Fi name or password into the source code.

## 5. Upload the main ESP32 sketch

1. Connect the main ESP32 to the computer with a USB data cable, following the hardware guide's power arrangement.
2. Open `AutonomousRobot/AutonomousRobot.ino`.
3. Select **Tools → Board → esp32 → ESP32 Dev Module** for the original classic ESP32 board. The package submenu name can vary with Arduino IDE.
4. Select the connected board under **Tools → Port**. Use its actual COM port, not a port number copied from another computer.
5. Click **Verify** and wait for compilation to finish.
6. Click **Upload** and wait for the upload to complete.
7. Open **Serial Monitor** at **115200 baud**. Reset the board if needed to see startup output.

If upload stays at “Connecting…”, check the selected board, COM port and USB cable. Some ESP32 Dev Module variants require holding **BOOT** while the upload begins, then releasing it once flashing starts.

## 6. Upload the XIAO sketch

1. Connect the XIAO ESP32-C3 with a USB data cable, following the hardware guide's power arrangement.
2. Open `OrionVoiceC3/OrionVoiceC3.ino`.
3. Select **XIAO_ESP32C3** from the installed esp32 board package.
4. Select the XIAO's actual COM port. It may differ from the main ESP32 port.
5. Click **Verify**, then **Upload**.
6. Reset the XIAO after a successful upload if it remains in download mode.

For board detection or bootloader recovery, follow [Seeed's XIAO ESP32-C3 guide](https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/). If normal uploading fails, hold **BOOT** while reconnecting USB to enter download mode, release it, reselect the port if it changes and upload again.

Leave other board options at their defaults unless your hardware requires a different setting. USB Serial Monitor output is diagnostic; the inter-board connection uses `Serial1` on the wired UART pins.

## 7. First startup and Wi-Fi provisioning

1. Disconnect power before checking the main-to-XIAO UART wiring. TX connects to the other board's RX, with a shared ground. Refer to the hardware guide for exact pins.
2. Power both boards and keep the robot still while the main ESP32 calibrates its IMU.
3. On a new installation, join **OrionNav-Setup** from a phone or laptop. The source's default setup-network password is **Orion123**.
4. If the portal does not open automatically, visit **http://192.168.4.1** while connected to that setup network.
5. Select the intended **2.4 GHz** Wi-Fi network, enter its password and save.
6. The main board joins that network and sends the credentials to the XIAO over UART. The XIAO does not run a separate setup portal.
7. Read both IP addresses on the OLED. Reconnect the laptop and phone to the same normal network as the robot.
8. Once calibration succeeds and both boards are online, the XIAO plays the startup sound sequence: first clip, a two-second pause, then the second clip.

The startup sounds confirm firmware readiness conditions. They do not establish a laptop connection or saved-map localization.

To clear robot Wi-Fi settings, keep the robot stationary, hold the touch sensor for about five seconds, then release it. The main board clears its configuration and coordinates the reset with the XIAO.

## 8. Connect the ground station

Start the Python application from the repository root. Open **Setup**, enter **Main ESP IP** and **XIAO IP** from the OLED, save and click **CONNECT ROBOT**.

Verify telemetry, LiDAR and battery measurements. Test short manual movements and Stop before mapping or autonomous operation. Follow the [setup and user guide](../docs/Setup_and_User_Guide.md) for mapping, localization, waypoints, missions, local AI and Android pairing.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `WiFiManager.h` or `U8g2lib.h` not found | Install the named library and version through Library Manager. |
| `driver/i2s_std.h` or an ESP32 API is unavailable | Check the installed Espressif board-package version and selected board. Do not substitute an old ESP32 core or an unrelated audio library. |
| A local project header is missing | Restore the complete sketch folder and keep its files together. |
| No COM port appears | Check the USB data cable, board power and the USB/serial driver required by that board. |
| XIAO waits for the main board | Check both boards are powered, UART TX/RX are crossed correctly and the protocol headers match. |
| No startup sound | Check successful IMU calibration, both Wi-Fi connections, fresh UART readiness messages, amplifier wiring and speaker power. |
| No phone or ground-station connection | Use the normal network and current IP addresses; the temporary setup portal address is not the running robot address. |
| Wrong movement or distance | Check motor direction, encoder signs, wheel diameter, counts and track width before changing navigation settings. |

When reporting a problem, include the board-package/library versions, selected board, relevant Serial Monitor output and the operation that failed. Remove private network credentials before sharing logs.
