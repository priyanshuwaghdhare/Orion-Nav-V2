# Orion-Nav V2

An autonomous mobile robot built **without ROS or Raspberry Pi**, with a Python ground station, ESP32 motor and sensor control, an Android companion and local AI voice interaction.

Developed by **Priyanshu Waghdhare**. Mapping, localization, planning and language processing run on the laptop. The robot uses a main ESP32 for motion and sensors, and a Seeed Studio XIAO ESP32-C3 for speaker playback.

[Setup guide](docs/Setup_and_User_Guide.md) · [Arduino setup](arduino_esp32_codes/README.md) · [Android APK](https://github.com/priyanshuwaghdhare/Orion-Nav-V2/releases/download/v2.0.0/Orion-nav.mobile.apk) · [CAD files](cad) · [Demo video](#demonstration)

<p align="center">
  <img src="docs/media/robot-angle.webp" alt="Assembled Orion-Nav V2 robot with LiDAR and OLED" width="440">
</p>

## Demonstration



https://github.com/user-attachments/assets/898f0238-94ac-43d9-9eb8-cb449395c707



The recording shows the physical robot moving, the Python ground station and the Android map interface, including localization and waypoint controls. Voice recognition and speech setup are covered in the [software guide](docs/Setup_and_User_Guide.md).

## Features

- Manual keyboard driving with W/A/S/D, Stop and Emergency Stop controls.
- LiDAR occupancy mapping while driving manually, with map saving and a return-to-start workflow.
- Localization against a saved map using current LiDAR observations.
- Named waypoints with position and arrival orientation.
- Mission programming with waypoint order, stop durations and looping.
- Global path planning, local obstacle checks and detour handling.
- Battery-voltage monitoring and a shared low-battery return-home threshold.
- Android map viewing, remote driving, waypoint/mission controls and phone microphone input.
- Local Whisper transcription, Ollama language processing and Piper speech synthesis through the robot speaker.
- System, telemetry and LiDAR monitors, plus sensor recording for troubleshooting.

## Ground station

The desktop interface brings manual control, mapping, localization, waypoints, missions, sensor status and battery settings into one application.

![Orion-Nav V2 Python ground station](docs/media/ground-station.webp)

*Main GUI overview, shown disconnected before a robot session.*

| Saved-map localization | Planned route to a waypoint |
| --- | --- |
| ![Saved map with aligned LiDAR observations](docs/media/localization.webp) | ![Waypoint and planned route on the saved map](docs/media/planned-route.webp) |

The screenshots show the saved environment, current scan observations, Home and a route to a named waypoint. Monitor the localization and planning indicators during operation; a rejected pose or route must be resolved before continuing.

## System architecture

### Shared Wi-Fi network

The laptop, Android phone and both robot boards connect to the same Wi-Fi router. The ground station receives sensor data from the main ESP32, sends motion commands back and streams synthesized speech to the XIAO. The phone exchanges map state, controls and microphone recordings with the laptop.

![Shared Wi-Fi architecture](docs/assets/system_architecture.png)

### Processing and control

Voice interpretation produces a structured request for the task manager. Navigation uses the map, accepted pose and live obstacle data to execute supported tasks. Manual control and Stop do not depend on a language-model reply.

<details>
<summary>View the system block diagram</summary>

![System processing and control block diagram](docs/assets/control_architecture.png)

</details>

The robot requires the laptop ground station for this navigation and AI implementation. Ollama and the speech models run locally on the laptop; they are not installed on the ESP32 boards.

## Hardware

| Component | Original build |
| --- | --- |
| Main controller | Classic 38-pin ESP32 Dev Module. |
| Audio controller | Seeed Studio XIAO ESP32-C3. |
| LiDAR | LDROBOT STL-19P / D500 kit. |
| Drive | Two N20 12 V geared motors with encoders and 34 mm wheels. |
| Motor driver | TB6612FNG. |
| Chassis support | Two ball caster wheels and two N20 motor holders. |
| IMU | MPU6050. |
| Display and setup reset | 1.3-inch OLED and TTP223 touch module for resetting saved Wi-Fi credentials. |
| Speaker system | MAX98357A amplifier and a repurposed speaker driver in its original enclosure, with the Bluetooth circuit removed. |
| Battery | Three 3.7 V, 2200 mAh cells in series: 11.1 V nominal, approximately 12 V pack; 2200 mAh capacity. |
| Power conversion | REES52 12 V-to-5 V buck converter, with 3.3 V-compatible logic connections as specified in the wiring guide. |
| Structure | Printed chassis stages, battery case and lid; complete STEP assembly and individual STL files are included. |
| Fasteners | M2 × 6 mm screws, M2 hex nuts and 11 M2 brass inserts, 4 mm long. |

See the [illustrated hardware components guide](docs/Hardware_Components.md) for component images, quantities and assembly details.

Use the [hardware connection guide](docs/Orion_Nav_V2_Hardware_Connections.md) for pin assignments, power distribution, voltage divider and capacitor connections. GPIO numbers refer to board labels, not physical positions along the 38-pin header.

| Assembled robot | Top view |
| --- | --- |
| <img src="docs/media/robot-front.webp" alt="Orion-Nav V2 assembled robot" width="360"> | <img src="docs/media/robot-top.webp" alt="LiDAR, speaker opening and OLED on the top plate" width="360"> |

## Mechanical design

| CAD assembly view | Opposite assembly view |
| --- | --- |
| ![Robot CAD assembly](docs/media/cad-front.webp) | ![Robot CAD assembly from the opposite side](docs/media/cad-rear.webp) |

- [Printable STL parts](cad/stl): base, middle stage, top stage, top, battery case and battery-case lid.
- [Complete STEP assembly, ZIP download](cad/step/nav-robot.step.zip): extract the archive before opening the STEP file in CAD software.

Import the STL parts into a slicer and confirm dimensions in millimetres before printing. Reference motors and electronics in the assembly are purchased components, not parts to print.

## Build and setup

### 1. Assemble and flash the robot

Follow the [hardware guide](docs/Orion_Nav_V2_Hardware_Connections.md), then the [Arduino setup instructions](arduino_esp32_codes/README.md). Keep each sketch's `.ino`, `.cpp` and `.h` files together in its matching folder.

The recorded Arduino installation uses **esp32 by Espressif Systems 4.0.0**, **WiFiManager 2.0.17** and **U8g2 2.36.19**. Upload `AutonomousRobot` to the main ESP32 and `OrionVoiceC3` to the XIAO ESP32-C3.

### 2. Install the Python application

Use **Windows 64-bit and Python 3.11 64-bit**. Clone the repository, or download and extract its ZIP. From the repository root in PowerShell:

```powershell
git clone https://github.com/priyanshuwaghdhare/Orion-Nav-V2.git
Set-Location .\Orion-Nav-V2
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r .\requirements.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe .\main.py
```

If you downloaded the repository ZIP instead, enter its extracted folder and start at the `py -3.11 -m venv .venv` command. Explicitly using the project interpreter means environment activation is optional.

The requirements install Python dependencies. **Ollama and the model weights are separate downloads.** Follow the [local AI and voice setup](docs/Setup_and_User_Guide.md#7-install-and-verify-the-local-ai-services) before using Orion Chat with speech.

### 3. Connect and verify manual motion

1. Power the robot and keep it still during calibration.
2. For first-time Wi-Fi setup, join **OrionNav-Setup**, open **http://192.168.4.1**, and save the intended 2.4 GHz network credentials. The default setup-network password is documented in the Arduino guide.
3. Connect the laptop to the same normal network as the robot.
4. In the GUI's **Setup** menu, enter **Main ESP IP** and **XIAO IP** from the OLED, save and click **CONNECT ROBOT**.
5. Select **MANUAL**. Test short W/A/S/D movements, release-to-stop and Emergency Stop before mapping.

### 4. Map, localize and navigate

Drive manually in **MAPPING**, finish the mapping workflow and save the map. For saved-map navigation, open that map, keep the robot stationary and click **LOCALIZE**. After accepted localization, use **SET WAYPOINT**, right-click the map to place a waypoint, select its orientation and name it.

For a programmed multi-waypoint mission, open **Mission → Program...**, set order and dwell times, save the program and save the map. Start **AUTONOMOUS** only after checking the pose, targets and available route. The [user guide](docs/Setup_and_User_Guide.md) explains these steps and the recovery controls in detail.

### 5. Pair Android and enable local voice

[Download Orion-Nav Mobile APK](https://github.com/priyanshuwaghdhare/Orion-Nav-V2/releases/download/v2.0.0/Orion-nav.mobile.apk).

Use **Orion Chat** in the ground station to start the phone service on the laptop's Wi-Fi IPv4 address and copy its pairing code. Enter that laptop address and code in the APK's connection settings. The phone and laptop must be on the same reachable network.

Verify a short greeting, transcript and reply before enabling **phone voice driving**. Test a simple existing waypoint and Stop before trying longer task sequences or repeated missions.

The Android application is distributed as a **prebuilt APK**. Android source code is not included in this repository.

## Localization conditions and limitations

Successful localization requires enough recognizable walls, corners and fixed obstacles matching the saved map. Features in several directions help distinguish position and heading. Many points on one flat wall, a large empty area or a repetitive corridor can still produce an ambiguous match.

Changed furniture, blocked scans, incomplete map coverage or a different LiDAR mounting can also cause rejection. Choose a distinctive mapped location, keep the robot still and check the accepted pose before autonomous operation. The [localization section](docs/Setup_and_User_Guide.md#54-localization-limits-and-choosing-a-starting-position) explains how to choose a starting position and troubleshoot failures.

A different chassis or sensor layout needs configuration and calibration. The original wheel-centre track width is **123 mm**, and encoder calibration is **1053 left / 1054 right counts per wheel revolution** using channel-A rising edges. Verify these values on the actual robot even when using the supplied CAD.

## Documentation and downloads

| Resource | Link |
| --- | --- |
| Hardware components, images and assembly details | [Illustrated guide](docs/Hardware_Components.md) |
| Hardware wiring and pin configuration | [Markdown guide](docs/Orion_Nav_V2_Hardware_Connections.md) · [PDF](docs/Orion_Nav_V2_Hardware_Connections.pdf) |
| Arduino board package, libraries and flashing | [Arduino setup](arduino_esp32_codes/README.md) |
| Python installation, tuning and operating steps | [Markdown guide](docs/Setup_and_User_Guide.md) · [PDF](docs/Orion_Nav_V2_Setup_Configuration_and_Operation_Guide.pdf) |
| Documentation index and architecture diagrams | [Documentation](docs/README.md) |
| Printable robot parts | [STL files](cad/stl) |
| Complete mechanical assembly | [STEP archive](cad/step/nav-robot.step.zip) |
| Android application | [APK download](https://github.com/priyanshuwaghdhare/Orion-Nav-V2/releases/download/v2.0.0/Orion-nav.mobile.apk) · [Release page](https://github.com/priyanshuwaghdhare/Orion-Nav-V2/releases/tag/v2.0.0) |
| Robot, ground-station and Android demonstration | [Video](#demonstration) |

## Repository layout

| Location | Contents |
| --- | --- |
| Root Python files | Ground station, mapping, localization, navigation, phone service and voice/task integration. |
| `requirements.txt` | Python runtime dependencies. |
| `assets/` | Icons and SVG controls used by the application. |
| `arduino_esp32_codes/` | Main ESP32 and XIAO sketches, with Arduino setup instructions. |
| `cad/` | Printable parts and compressed STEP assembly. |
| `docs/` | Hardware/software guides, diagrams and project media. |

Models, `.venv`, phone pairing identities, private maps and sensor recordings are local runtime data and are excluded from the repository.

## License and attribution

See [LICENSE](LICENSE) for the project license. External libraries, model weights and voice datasets have their own terms; see [VOICE_CREDITS.md](VOICE_CREDITS.md) for the companion voice attribution.


