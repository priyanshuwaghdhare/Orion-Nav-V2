# Orion-Nav V2

Setup and User Guide

Orion-Nav V2 uses a Python ground station for mapping, localization and autonomous navigation. An Android companion provides remote controls and voice input, while a local language model runs on the laptop.

Start by downloading the project and installing the Python environment. Then connect the robot, test manual driving and create a map before enabling autonomous navigation.

### Contents

1. Install the Python ground station.
2. System architecture.
3. Configure robot geometry and LiDAR orientation.
4. Set up Wi-Fi and connect the robot.
5. Build, save and localize a map.
6. Add waypoints and run missions.
7. Set up the local language model and voice.
8. Pair Android and use Orion Chat.
9. Sensor recording and troubleshooting.
10. Reference links.

## 1. Install the Python ground station

### 1.1 Prepare a new computer

Use Windows 64-bit and Python 3.11 64-bit. For Ollama, its Windows documentation specifies Windows 10 22H2 or newer. Install an available maintained Python 3.11 patch release; verify it with the command below. Ollama is installed separately later. Internet is needed to download Python packages and models initially.

On the repository page, select Code > Download ZIP. Extract the ZIP and rename the extracted project folder to orion_navV2. You can also clone the repository with Git. Do not run from inside a ZIP preview. Keep the full project structure: main.py, supporting Python modules, assets, model setup scripts and requirements.txt. Download the Android APK from this repository’s Releases section when you reach the phone setup steps. Android source code is not included.

The commands below use a project folder named orion_navV2 on your Desktop. If you extracted it elsewhere, replace the path in Set-Location with your project folder.

```powershell
Set-Location (Join-Path $env:USERPROFILE 'Desktop\orion_navV2')
Test-Path .\main.py
Test-Path .\requirements.txt
py -3.11 --version
```

Both Test-Path commands should print True. Stop and correct the folder if either prints False.

### 1.2 Create the virtual environment and install requirements

requirements.txt is included in the downloaded project. Create .venv first, then let pip read that file and download the required packages. Run these commands from the project root in PowerShell:

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r .\requirements.txt
.\.venv\Scripts\python.exe -m pip check
```

The final command should report No broken requirements found. The -r command installs the packages listed in requirements.txt. pip reads the file and installs the packages into .venv.

[Python’s venv documentation](https://docs.python.org/3.11/library/venv.html) explains isolated environments. Activation is optional because all commands above explicitly use the project interpreter. This also avoids changing PowerShell’s execution policy. If you prefer an activated prompt, run .\.venv\Scripts\Activate.ps1 when permitted by your existing policy; continue using explicit interpreter paths if activation is blocked.

For the remaining examples, set these variables in each new PowerShell window after entering the project folder:

```powershell
$project = (Get-Location).Path
$python = Join-Path $project '.venv\Scripts\python.exe'
& $python -c "import sys; print(sys.executable)"
```

The printed executable must be inside this project’s .venv. Do not copy another computer’s .venv into the repository; users create their own environment.

### 1.3 What the requirements provide

| Package group | Used for |
| --- | --- |
| PySide6, PySide6_Addons, PySide6_Essentials, shiboken6 | Qt desktop windows, controls, signals and GUI bindings. |
| numpy, scipy | Numerical processing, geometry, matching and speech resampling. |
| faster-whisper, ctranslate2, av, tokenizers | Speech transcription, inference, audio decoding and tokenization. |
| huggingface-hub, hf-xet, filelock, fsspec, tqdm, colorama | Model retrieval, caching, file coordination and download progress. |
| piper-tts, onnxruntime, pathvalidate | Speech synthesis, ONNX inference and Piper’s dependency support. |
| cryptography, cffi, pycparser | Local phone-service certificate/key handling and related native bindings. |
| httpx2, httpcore2, anyio, h11, idna, truststore | HTTP transport dependencies used by the installed model-download stack. |
| click, PyYAML, flatbuffers, protobuf, packaging, typing_extensions | Supporting CLI, configuration, serialization and compatibility dependencies. |

requirements.txt contains the runtime packages and their supporting dependencies. Ollama and downloaded model weights are not Python packages and are not installed by pip. Python standard-library modules need no separate installation. Development tests use pytest separately; it is not necessary to run the application.

### 1.4 Start the GUI

```powershell
& $python .\main.py
```

Keep PowerShell available for diagnostics. A GUI opening successfully verifies startup, not robot connectivity or model availability. Close the application before editing configuration files and restart afterward.

## 2. System architecture

### 2.1 Shared Wi-Fi network

![Orion-Nav V2 shared Wi-Fi architecture](assets/system_architecture.png)

Connect the laptop, both robot boards and the Android phone to the same Wi-Fi router. Dashed grey lines show Wi-Fi connections. Blue arrows show the data exchanged between devices through that router; they do not represent additional direct Wi-Fi connections.

The main ESP32 receives drive commands and sends sensor readings to the laptop. The XIAO receives speech audio from the laptop. Android exchanges microphone input, remote commands, map data and replies with the ground station. The router carries this traffic; it does not run navigation or AI software.

### 2.2 System block diagram

![Orion-Nav V2 system block diagram](assets/control_architecture.png)

The ground station separates language interpretation from task execution and motion control. Voice input passes through Whisper and Ollama; the task manager validates the request and selects goals. Navigation uses the map, accepted pose and live obstacles to produce motion commands. Sensor feedback from the main ESP32 updates mapping and localization. Manual drive and stop controls do not require the language model.

Task results and chat replies pass to Piper for speech synthesis. Audio is sent to the XIAO, which drives the amplifier and speaker. The shared Wi-Fi diagram shows the network connections; this block diagram shows the processing and control paths.

### 2.3 Components

The laptop runs the ground station and local AI services. The robot does not run the local language model. The Android phone supplies microphone input and remote controls; it is not required for basic laptop driving or mapping.

| Component | Responsibility |
| --- | --- |
| Main ESP32, 38-pin board | Reads LiDAR, encoders, IMU and battery measurements; controls motors; reports telemetry; manages initial Wi-Fi provisioning and OLED status. |
| XIAO ESP32-C3 | Joins Wi-Fi using credentials passed from the main ESP, reports status and plays received speech through the amplifier and speaker. |
| Python ground station | Displays maps and sensor data, estimates robot pose, localizes on saved maps, manages waypoints, plans routes, handles detours and executes missions. |
| Local AI on the laptop | Whisper transcribes phone audio; Ollama provides language interpretation and replies; Piper synthesizes speech. Structured tasks pass through application validation before navigation. |
| Android companion | Displays ground-station state and map layers, provides remote controls and sends microphone recordings to the laptop. The APK is supplied as a downloadable binary; Android source is not included. |

### 2.4 Data flow

During manual driving, the GUI converts keyboard input into motion requests and sends them to the main ESP over Wi-Fi. The main ESP performs wheel control and sends sensor data back. The ground station uses LiDAR and odometry for mapping and saved-map localization.

During autonomous operation, the ground station selects the next waypoint, plans a path, checks motion against obstacles and sends velocity commands. A rejected or missing route is not a completed task. Watch the planning, localization and task indicators to confirm that the task is progressing.

During a phone voice interaction, the phone uploads audio to the laptop service. Whisper produces text. The application and local language model interpret the request against available map/task context. The validated executor handles supported actions. Piper generates a reply and the XIAO plays it. Battery readings and task results come from the ground station’s live state.

| Link | address / port |
| --- | --- |
| Ground station to main ESP | UDP target port 5000. |
| Main ESP to ground station | Laptop UDP receive port 5001; listener binds local interfaces. |
| Android to ground station | HTTPS on the laptop Wi-Fi IPv4 address, TCP 8766. |
| Ground station to XIAO | TCP 8765; 22050 Hz, signed 16-bit mono speech protocol. |
| Ground station to Ollama | Local HTTP at 127.0.0.1:11434; chat endpoint /api/chat. |
| Main ESP to XIAO | Wired UART for provisioning and status; not the phone’s audio path. |

### 2.5 Setup sequence

1. Assemble and verify wiring using the hardware guide; flash the matching firmware to both boards.
2. Install the laptop software and review geometry and LiDAR mounting settings.
3. Provision robot Wi-Fi and enter the two robot IP addresses in Setup.
4. Verify telemetry and manual movement before mapping.
5. Create and save a map, then reopen it and verify localization.
6. Add waypoints, program a mission and test autonomous operation.
7. Install local AI models and pair the Android APK.
8. Use monitors and sensor recordings when investigating faults.

Do not start with voice-driven navigation. First establish that the same route works reliably through the GUI.

## 3. Configure the robot geometry and LiDAR

### 3.1 What needs changing on another robot

With identical electronics, CAD, wheel dimensions, encoder configuration and LiDAR mounting, begin with the existing defaults. Still verify wheel direction, measured battery voltage and localization on the assembled robot. Tire compression, motor tolerances, wiring direction and sensor mounting can differ between builds.

For different hardware, update the physical values before making maps. Keep matching values consistent in the main ESP firmware wherever that firmware also uses them. Changing only a GUI display value cannot correct reversed encoders or an incorrect firmware motor model.

| Setting in config.py | value and meaning |
| --- | --- |
| WHEEL_DIAMETER_M | 0.034 m. Effective rolling diameter of the driven wheels; affects distance conversion. Measure under normal load. |
| TRACK_WIDTH_M | 0.123 m. Distance between left and right wheel contact-line centers; affects turning geometry. |
| LEFT_COUNTS_PER_REV | 1053.0. Left encoder counts for one output-wheel revolution using the implemented counting method. |
| RIGHT_COUNTS_PER_REV | 1054.0. Corresponding right-wheel count; do not substitute a motor datasheet quadrature count without checking how edges are counted. |
| ROBOT_BODY_DIAMETER_M | 0.15 m. Approximate body footprint; must cover protruding parts that could collide. |
| ROBOT_SAFETY_MARGIN_M | 0.03 m. Additional collision clearance used with the body footprint. GLOBAL_PLANNER_SAFETY_MARGIN_M separately sets global-planner clearance, also 0.03 m in this release. |
| MANUAL_LINEAR_VELOCITY | 0.075 m/s. Keyboard driving speed. Start with the supplied low speed. |
| AUTONOMOUS_MAX_LINEAR_VELOCITY | 0.075 m/s. Autonomous speed ceiling, not a guarantee of constant speed. |
| MAX_ANGULAR_VELOCITY | 0.10 rad/s. Navigation angular-velocity ceiling. |
| LOCAL_COSTMAP_INFLATION_RADIUS_M | 0.06 m. Cost expansion near local obstacles; different from the robot’s physical collision radius. |

Measure wheel travel over a known straight distance and compare it with estimated travel. Then test a measured turn. Incorrect straight distance points toward wheel/count scaling; incorrect turns can involve track width, encoder scaling, slip or yaw estimation. Correct the cause rather than compensating with planner thresholds.

The body radius plus 0.03 m margin gives approximately 0.105 m collision radius. A larger robot needs a larger footprint. Narrow passages that become invalid after entering correct dimensions may genuinely be too narrow.

### 3.2 Exact LiDAR orientation block

Open lidar.py and find the method named lidar_to_robot. The method starts with:

```python
    def lidar_to_robot(
        angle_deg: float,
        distance_mm: float,
    ) -> tuple[float, float]:
```

Keep the method signature unchanged. Inside it, keep the distance conversion and the existing x_lidar / y_lidar calculations. The mounting block is identified by these lines:

```python
        x_robot = -y_lidar
        y_robot = x_lidar
        return (x_robot, y_robot)
```

The robot frame is +X forward, +Y left. The raw scan convention is clockwise; the current conversion already applies the necessary sign and mounting transform. For the original mount, a raw 90-degree measurement points forward in the robot frame, and raw zero points left. Do not assume raw zero means robot-forward.

If the LiDAR is rotated relative to the original mounting orientation, replace only the three mounting lines above with this block. Keep the same indentation as the surrounding function:

```python
        mount_yaw_delta_deg = 0.0
        mount_yaw = math.radians(mount_yaw_delta_deg)
        base_x = -y_lidar
        base_y = x_lidar
        x_robot = (math.cos(mount_yaw) * base_x
                   - math.sin(mount_yaw) * base_y)
        y_robot = (math.sin(mount_yaw) * base_x
                   + math.cos(mount_yaw) * base_y)
        return (x_robot, y_robot)
```

math is already imported in the file. The new value is an additional physical rotation relative to the original installation, not the LiDAR’s raw bearing.

| Physical rotation from the original mount, viewed from above | mount_yaw_delta_deg |
| --- | --- |
| Unchanged mounting | 0.0 |
| Quarter turn counterclockwise | 90.0 |
| Quarter turn clockwise | -90.0 |
| Half turn | 180.0 |

Restart the application and test a flat wall in front, then a wall on the left. Check live LiDAR in the robot frame before mapping. The transformation must place the walls on the correct sides. Apply the correction once; do not also rotate the same data elsewhere in the GUI or firmware.

This block handles rotation at the original sensor position. The mapping implementation assumes the LiDAR is centered at the robot reference point. Moving it forward, sideways or away from the wheel midpoint requires a consistent translation/extrinsic review, including motion compensation. A yaw-only edit does not handle that change. After a mounting or geometry change, make a fresh map rather than judging the new geometry against an old map.

### 3.3 Map size and advanced settings

Map cells are 0.02 m in the 600 by 600 grid, giving a 12 by 12 m map. The local costmap covers 3 by 3 m at 0.02 m resolution. Changing resolution or dimensions affects memory, computation and map compatibility; change these only with a deliberate new-map test.

Saved-map matching is configured in saved_map_matcher.py; autonomous control settings are in autonomous_controller.py. Some similarly named localization and acceleration constants in config.py are not connected to those execution paths. Editing an unused setting will have no effect. In particular, do not relax localization acceptance checks to hide poor scans or incorrect geometry. Review the actual caller before changing an advanced parameter.

Battery divider calibration, motor polarity, encoder polarity and wheel PID/feedforward belong to the main ESP firmware. Speaker wiring and playback limits belong to XIAO firmware. Refer to the hardware/firmware documentation for those changes; this guide does not prescribe a new pin assignment.

## 4. Provision Wi-Fi and connect the robot

### 4.1 First power-up and WiFiManager

1. Place the robot safely with wheels clear for the initial motor-direction test. Verify the separate hardware guide’s power rails and common grounds before switching on.
2. Power the robot and allow calibration to complete while it remains still.
3. If credentials have not been saved or the configured network cannot be joined, the main ESP opens its setup access point.
4. Join the setup Wi-Fi named OrionNav-Setup from a phone or laptop. The firmware’s default setup password is Orion123, unless changed in your firmware.
5. If the captive portal does not open automatically, browse to http://192.168.4.1 while connected to that setup network.
6. Open WiFiManager’s Wi-Fi configuration, choose the intended 2.4 GHz network, enter its password and save.
7. Allow the main ESP to join that network. It passes credentials over the wired UART link to the XIAO; do not expect a second independent WiFiManager setup portal on the XIAO.
8. Read the main ESP and XIAO addresses on the OLED. Reconnect the laptop and phone to the normal network used by the robot.

The setup portal address 192.168.4.1 is not normally the running robot IP. Do not remain connected to the temporary setup access point after provisioning. Use a private network that permits devices to communicate; client isolation or a guest network can block the robot even when all devices show Wi-Fi connected.

The startup sounds indicate the firmware’s readiness conditions, including calibration and board Wi-Fi state. They do not prove the laptop is connected or that localization succeeded.

### 4.2 Enter the two board IP addresses

1. Start main.py and open Setup from the menu bar.
2. Enter the main board’s address in Main ESP IP.
3. Enter the audio board’s address in XIAO IP.
4. Click SAVE. These are saved in the GUI’s user settings.
5. Click CONNECT ROBOT, or use Robot > Connect.
6. Check live telemetry, battery updates and sensor data before moving.

Main ESP IP is the motion/telemetry target. XIAO IP is the speaker target. Neither field should contain the phone IP or the Wi-Fi gateway. If the router assigns different addresses later, update both relevant fields. Router DHCP reservations can keep these addresses stable.

Setup > RESET clears the GUI’s saved board addresses. It does not erase Wi-Fi credentials on the physical boards. To change the robot’s stored network, use the firmware’s touch-reset procedure: while stationary, hold the TTP223 touch input for about five seconds and release. The main ESP clears provisioning and coordinates reset with XIAO. Confirm the setup network returns before provisioning again.

### 4.3 Verify manual driving

1. Select MANUAL. Give keyboard focus to the driving workspace rather than a text box or an open dialog.
2. Briefly press W and release. Both wheels should move the robot forward, then stop after release.
3. Briefly test S, A and D, one at a time. Verify actual direction before allowing floor driving.
4. Test SPACE and the Emergency Stop control. Keep an accessible physical power switch available.
5. Lower the robot onto a clear floor and repeat at the default low speed. Watch for straight travel, correct turns and stable telemetry.

| Key | Manual action |
| --- | --- |
| W or Up | Forward. |
| S or Down | Reverse. |
| A or Left | Turn left. |
| D or Right | Turn right. |
| SPACE | Stop. |

Key release stops the request; do not expect a tap to start continuous driving. Modal windows or text-entry focus can prevent drive keys from reaching the controller. Emergency Stop also cancels/disarms relevant application task control. This software control is not a certified hardware emergency-stop system.

### 4.4 Use the monitors now

Monitor > System opens application/control messages. Use it for connection events, mapping/localization outcomes and planning failures. Monitor > Telemetry shows received robot data and is useful for checking continuity of encoder, IMU and battery reports. Monitor > LiDAR separates scan data and LiDAR diagnostics.

Open these views before changing algorithms. If telemetry stops, solve the link first. If telemetry is live but scans are absent or incomplete, investigate the LiDAR path before localization. A connected icon alone is not proof that all sensor streams are fresh.

## 5. Build, save and localize a map

### 5.1 Manual mapping

1. Connect the robot, verify sensor updates and place it at the intended start/Home location. Keep it still initially.
2. Select MAPPING. A new mapping session starts; if a saved map is open, confirm the explicit prompt only when you intend to start a new map.
3. Wait for start initialization. The mapping workflow establishes Home at the start position.
4. Drive manually using W, A, S and D. Move slowly, cover accessible areas and observe the building map. Mapping does not automatically explore the room.
5. Revisit previously seen areas where practical and avoid excessive wheel slip or fast turns. Do not move the robot by hand during a mapping session.
6. When coverage is sufficient, use Stop Mapping & Return to Start in the mapping workspace.
7. Monitor the return. Keep the route clear; use Cancel Return if necessary. Wait for the workflow to finish before saving normally.
8. Use Save Map and choose a meaningful name. Verify the saved file exists.

Selecting MAPPING again while already mapping does not intentionally start a second new session. Starting a new session after opening a saved map clears the in-memory working map only after confirmation, so save important edits beforehand.

If the return fails, the workflow offers Retry Return, Resume Mapping and, in applicable paused/failed states, Save Without Returning. Saving without return does not mean the robot physically reached Home. The ordinary File > Save controls may remain unavailable until the mapping workflow reaches a saveable state.

### 5.2 Save location and persistence

Use the project’s map directory and the .orionmap format for maps you want listed by the phone service. File > Save Map updates the working map file; Save Map As creates another named file. File > Open Map loads a saved map. File > Delete Map removes a selected saved map, so use it intentionally.

Map files, waypoint definitions and mission settings describe a specific environment and geometry. They are not a substitute for localization on a new session. Keep private room maps out of a public repository unless deliberately sharing them.

### 5.3 Localize on a saved map

1. Stop motion and open the saved map through File > Open Map.
2. Ensure the main ESP is connected and fresh LiDAR/telemetry are arriving.
3. Place the robot where its surroundings are represented in that map; keep it stationary.
4. Click LOCALIZE and wait for the outcome. Watch the localization indicator and System monitor.
5. Proceed only after accepted localization. Check that the turtle pose, heading and nearby walls align plausibly.

### 5.4 Localization limits and choosing a starting position

Localization works by comparing the current LiDAR scan with the saved map. For a reliable match, the scanner needs to see enough walls, corners and stationary obstacles that are also present in that map. Several distinct features spread around the robot are more useful than many points from one flat wall. The surroundings do not have to be identical, but enough of their geometry must still match.

A large open area with few LiDAR returns, a single long wall, or a corridor with repeated doors can leave the position or heading ambiguous. Furniture moved since mapping, people blocking the scan, an incomplete map or a changed LiDAR mounting can also reduce matching quality. More visible obstacles alone do not guarantee success: their arrangement must agree with the saved map.

For the first localization attempt, choose a mapped area where the LiDAR can see multiple wall directions, a corner and other fixed features. Keep the scanner unobstructed and the robot still, then click LOCALIZE. If it fails, move the robot to a more distinctive mapped position, stop and try again. Rebuild the map if the room layout or sensor mounting has changed substantially. Do not bypass a rejection by weakening the acceptance thresholds or start autonomous movement with an unverified pose.

The saved-map localization flow checks scan freshness, matching quality and further confirmation scans. Movement during the attempt can invalidate it. A rejection means the application did not accept the pose; repeatedly clicking without changing conditions will not improve the evidence.

If localization fails, verify the correct map is loaded, the LiDAR mount transform is correct, the environment resembles the saved map and the robot is not in an ambiguous repetitive area. Try a distinct, well-observed location with the robot still. Do not enable autonomy using an unverified pose.

## 6. Waypoints, missions and autonomous operation

### 6.1 Add a waypoint precisely

The current GUI button is SET WAYPOINT, even if it is described informally as “add waypoint.” A saved map must be open and the robot must be localized. End an active mission before editing.

1. Click SET WAYPOINT and choose Normal waypoint or Home waypoint in the type dialog.
2. Right-click the desired reachable position on the map. This selects the waypoint’s X/Y position; it is not a left-click placement step.
3. Left-click the newly placed marker to open its orientation wheel.
4. Left-click the required arrow on that wheel to select the heading. The wheel provides discrete heading choices.
5. For a normal waypoint, enter its unique name when prompted after selecting orientation. Use clear names such as kitchen or class1.
6. Repeat for further normal waypoints, then save the map.

There can be one Home waypoint. If the map already has Home, remove it deliberately through Control > Remove Home Waypoint before placing another. Do not remove Home casually: return behavior depends on it. CLEAR WAYPOINT has a separate option for also removing Home.

Left-click an existing marker to edit its orientation. Mission > Rename Waypoint changes a waypoint name. Heading describes the robot’s desired orientation at that waypoint; it does not rotate the entire saved map. Keep waypoints in free space with enough room for the robot footprint and final turn.

### 6.2 Program a mission

1. Open Mission > Program....
2. Review the normal waypoint rows. The mission programmer requires at least two normal waypoints for a programmed multi-waypoint mission.
3. Set each waypoint’s priority/order and stop duration. Use distinct priorities and nonnegative dwell times.
4. Choose loop behavior when required; a loop repeats the programmed normal-waypoint route until stopped or interrupted by applicable power/task handling.
5. If using low-battery return, enable the mission’s return-home option and check Home is valid.
6. Save the mission dialog, then save the map explicitly to persist the edited waypoint/mission settings.
7. Verify accepted localization and click AUTONOMOUS. Observe the first planned route and motion closely.

Home is not an ordinary normal-waypoint row in the repeating mission sequence. Do not assume every finite mission automatically returns Home; use supported return/task behavior deliberately. Adding another normal waypoint invalidates the existing program in the workflow, so program and save the mission again after such edits.

During operation, watch the selected target, planned path, detour and localization/planning states. Manual control, Stop or another task can cancel or replace navigation. A failed route should not be counted as a visited waypoint. Test a simple route before longer repeated missions.

### 6.3 Shared low-battery threshold

Set RETURN HOME BELOW in the main GUI’s Power section. This is the shared voltage threshold; the mission dialog displays that value rather than maintaining an independently editable threshold. Select a threshold appropriate for the actual battery chemistry, cell count, load sag and protection system. The control’s wide numeric range is not a statement that the robot accepts that supply voltage.

A value of zero disables the configured threshold. The power logic uses multiple fresh low-voltage samples rather than one transient reading, with recovery hysteresis. A mistaken threshold above the normal battery voltage will correctly trigger the low-battery state; fix the setting rather than the planner.

Return Home still requires a valid Home, accepted localization, robot connection and a feasible route. If return is unavailable, the robot cannot return Home. Voltage monitoring and a spoken request to charge are not a charger or a replacement for battery protection. Confirm voltage calibration against a meter before relying on this feature.

## 7. Install and verify the local AI services

### 7.1 Models and locations

Install this section after normal GUI navigation works. The Python requirements supply the inference libraries, but model weights must also be downloaded. Ollama is an external Windows application; its executable is not placed inside .venv by pip. Its model storage can be kept inside the project.

| Path / service | Purpose |
| --- | --- |
| models/ollama | Ollama model storage when OLLAMA_MODELS is configured as below. |
| models/whisper | English base.en speech-recognition cache. |
| models/piper | Piper voice weights, JSON configuration and model attribution files. |
| data/phone-station | Local phone-service pairing identity and state; private to this installation. |
| http://127.0.0.1:11434 | Ollama service on the same laptop. |

These downloads can be large. Keep model licenses/attribution and do not assume Python package licensing also covers voice/model weights. After initial setup, the local inference path can run without cloud inference; Wi-Fi between the devices is still required.

### 7.2 Install Ollama and choose its storage

Install [Ollama for Windows](https://ollama.com/download/windows). Its [Windows setup documentation](https://docs.ollama.com/windows) covers background service and model-directory configuration. Open a new PowerShell window after installation, enter the project root and set $project and $python again as in section 1.2. Verify:

```powershell
ollama --version
```

To keep the model data in this project, set the model directory before pulling the model:

```powershell
$ollamaModels = Join-Path $project 'models\ollama'
New-Item -ItemType Directory -Path $ollamaModels -Force |
    Out-Null
[Environment]::SetEnvironmentVariable(
    'OLLAMA_MODELS', $ollamaModels, 'User')
$env:OLLAMA_MODELS = $ollamaModels
```

Quit any existing Ollama tray/background instance, then restart it so it inherits the new environment. Merely setting a variable in PowerShell does not update an already running background server. An alternative is to leave a foreground server running in this window:

```powershell
ollama serve
```

If the address is already in use, an Ollama server is probably already running. Confirm that instance has the intended model-storage environment; do not start competing servers. Keep a foreground server window open while testing.

In another PowerShell window, download and verify the model used by the code:

```powershell
ollama pull qwen2.5:3b
ollama list
Invoke-RestMethod 'http://127.0.0.1:11434/api/tags'
```

qwen2.5:3b must appear. The model tag in orion_chat.py must match an installed model. Changing to a different model requires language/task validation testing; larger models also change latency and memory needs. 

### 7.3 Verify Ollama’s chat response

Run this in PowerShell while Ollama is running:

```powershell
$body = @{
    model = 'qwen2.5:3b'
    stream = $false
    messages = @(
        @{ role = 'user'; content = 'Reply with one hello.' }
    )
} | ConvertTo-Json -Depth 6
$reply = Invoke-RestMethod `
    -Uri 'http://127.0.0.1:11434/api/chat' `
    -Method Post -ContentType 'application/json' `
    -Body $body -TimeoutSec 120
$reply.message.content
```

A text response verifies the local model endpoint. It does not verify robot commands, microphone upload or speaker playback. If this fails, fix Ollama before testing the complete voice chain.

### 7.4 Download the Whisper English model

Return to the project directory and initialize $python if using a new shell. Run this complete block, including the opening and closing PowerShell here-string lines:

```powershell
@'
from pathlib import Path
from faster_whisper import WhisperModel
cache = Path('models/whisper').resolve()
cache.mkdir(parents=True, exist_ok=True)
WhisperModel(
    'base.en', device='cpu', compute_type='int8',
    cpu_threads=2, download_root=str(cache)
)
print('Whisper model ready:', cache)
'@ | & $python -u -
```

The first run downloads weights; wait until it finishes. The phone worker expects a local model cache. Installing faster-whisper without downloading weights does not satisfy that requirement. The base.en model is English-only; other languages require a deliberate model/configuration change, not just a phone language setting.

Verify the loader used by the phone path:

```powershell
& $python -u -c "from pathlib import Path; from phone_mic import transcriber; transcriber(Path('models/whisper').resolve()); print('Whisper loader OK')"
```

If a phone request later times out despite this check passing, inspect the phone worker startup and System/Orion Chat diagnostics. An in-process model load and the service’s subprocess request path are different tests. Do not keep increasing timeouts without checking where the worker stalls.

### 7.5 Install and test the companion voice

```powershell
& $python .\setup_companion_voice.py
```

Wait for Companion voice ready. The helper installs the matching en_US-hfc_female-medium ONNX weights, JSON and model card. Select Bright companion in Orion Chat. Bright companion uses a higher-pitched voice profile. Original Ryan requires its own matching model files and is not installed by this helper.

Generate a short test file:

```powershell
$sample = Join-Path $project 'companion_test.wav'
& $python .\companion_speech.py `
    --models .\models\piper --output $sample `
    --style companion --text 'Hello! Orion is ready.'
```

Listen locally if desired, then test the robot speaker separately using the actual XIAO address:

```powershell
$xiaoIp = Read-Host 'Enter the XIAO IPv4 from the OLED'
& $python .\send_wav_to_xiao.py $xiaoIp $sample
```

An OK response and audible playback establish the audio link. Keep responses short: the playback format is mono 22050 Hz, 16-bit PCM with a 30-second limit. Fuzzy or weak sound should be investigated through audio level, amplifier power, wiring and speaker mounting rather than by changing navigation logic. The test WAV is a generated local artifact, not a required source file for GitHub.

## 8. Pair Android and use Orion Chat

### 8.1 Identify the laptop address

The phone connects to the laptop, not directly to the main ESP for voice understanding. Run:

```powershell
ipconfig
```

Under the active Wi-Fi adapter, note IPv4 Address. Do not use Default Gateway, a disconnected adapter, a public IPv6 address or an old address from another network. Keep the phone and laptop on a network that allows direct communication.

There are three distinct entries: Main ESP IP and XIAO IP in Setup, plus the laptop IPv4 for the phone service. For example, all may start with the same network prefix but their final host numbers are different. Never copy one address into every field.

### 8.2 Start the service and pair the APK

1. Open Orion Chat from the GUI menu bar.
2. In the field next to Save Phone IP, enter the laptop’s current Wi-Fi IPv4 address. Despite that label, the service needs the laptop address on which it listens.
3. Click Save Phone IP and wait for Phone service ready at the laptop address on port 8766.
4. Click Copy Pairing Code.
5. Install the Orion-Nav mobile APK downloaded from the GitHub project’s Releases/download area. Android may ask for permission to install from that download source.
6. Open the APK’s connection settings, enter the laptop address and paste the pairing code into the corresponding pairing field. Save/connect using the controls in that APK version.
7. Grant microphone permission when Android requests it.
8. Confirm connected state and live map/battery updates before trying voice.

APK setting labels may vary by released binary; Android source is not part of this repository. Use the Android version requirements listed with the APK release.

Pairing data and certificate/key material belong to this installation. Do not publish them or paste them into a public issue. The APK connects directly to the phone service; no browser microphone page is needed. Preserve working pairing identity across routine restarts.

### 8.3 First voice and navigation checks

1. With the robot stationary, speak a short greeting. Verify the transcript and response before enabling movement.
2. Ask for battery status with live telemetry connected. Compare the spoken voltage to the GUI reading.
3. Open the correct map and confirm localization. Test an ordinary route through GUI controls first.
4. In Orion Chat, enable Enable phone voice driving when you intend to authorize phone voice tasks.
5. Speak a simple destination request using an existing waypoint name. Observe the validated task, planned route and actual movement.
6. Test Stop. Then test a short ordered sequence such as kitchen followed by Home, using names present on your map.
7. Test a programmed mission for one run before requesting multiple repetitions or a loop.

Examples demonstrate supported behavior, not a fixed list of phrases to copy. Destinations come from the current map. Message delivery is not supported in this version.

Typed requests in Orion Chat use the preview behavior rather than automatically authorizing physical trips. Phone task execution requires the relevant enable state. For direct laptop navigation, use the saved-map command field or the navigation controls.

Voice-based localization still requires valid scan conditions and application acceptance. If the robot asks permission to localize or retry, a follow-up is part of a pending task. If it cannot understand the answer or does not continue, stop and inspect logs rather than claiming the task succeeded. Multi-stop, finite/loop mission, interruption and recovery behavior should be acceptance-tested on the actual release before unattended use.

### 8.4 Use the mobile controls

After pairing, open a map on the laptop and confirm the phone shows that same map and robot state. The phone mirrors ground-station data; it does not construct an independent map. When opening a saved map through the phone, confirm the laptop also loads the intended map. Map creation remains a ground-station workflow.

Use the APK’s map view and Layers control to inspect LiDAR returns, planned route, detour route and obstacle inflation when supplied by the ground station. A layer switch changes visibility, not the robot’s safety footprint or planner tuning. Open the enlarged map for inspection and zoom; use the designated edit-map workflow for waypoint changes and save them deliberately.

For joystick driving, enter the APK’s manual-driving page and ensure the ground station is in an appropriate manual/idle control state. Move the joystick briefly and release to verify stopping. Do not combine joystick requests with an active autonomous task. The phone-control lease is short (0.35 seconds in the backend), so stale requests are not intended to hold a drive command indefinitely. Test interruption and Emergency Stop before routine driving.

Home-screen battery and localization/planning indicators reflect the ground station. A missing battery value or an empty route does not necessarily mean pairing failed: check the main ESP connection, current map and actual task state separately.

### 8.5 Daily start and shutdown

For a normal session: power the robot and let calibration finish; connect the laptop to the normal network; start Ollama if using AI; launch main.py; confirm Setup addresses and connect; open a saved map and localize; check Home and the battery threshold; then enable autonomy or authorized phone tasks. If the laptop IP changed, update the phone-service address and APK connection address.

At shutdown, stop/cancel motion and loops first, save intended map edits, stop any sensor recording and wait for its closed message, disconnect and close the ground station, then switch off the robot. A stopped application should not be treated as a saved resumable mission. The task state is not a persistent task-recovery system across application restarts.

## 9. Sensor recordings and troubleshooting

### 9.1 Record a reproducible fault

1. Connect the robot and open Monitor > System and the relevant sensor monitor.
2. Choose File > Start Sensor Recording before reproducing the issue.
3. Perform a short controlled test. Note what you commanded, where the robot was and the approximate time of failure.
4. Choose File > Stop Sensor Recording. Stopping recording stops logging, not robot motion; stop motion separately.
5. Wait for the recording-closed message in System before copying the file.
6. Find the JSONL file under recordings in the project root. Its name contains a timestamp and unique suffix.

The recording captures application/sensor/control events for offline inspection. It is not a screen video, microphone recording or a saved navigation map. A recording with dropped events or an incomplete close cannot be treated as complete evidence.

### 9.2 Generate an offline recording summary

From the project root, with $python initialized:

```powershell
$recording = Read-Host 'Paste the full recording JSONL path'
& $python .\recording_tools.py $recording `
    --output .\sensor_report.json
Get-Content .\sensor_report.json
```

The tool reads a recording and summarizes data without connecting to the robot or replaying motion commands. Review clean closure, written/dropped counts, event counts, complete scans and odometry/scan timing coverage. A clean report does not independently prove localization accuracy; relate it to the physical test and the GUI outcome.

Keep raw recordings, maps, pairing files, local Wi-Fi data and private room information out of public uploads by default. For a bug report, share the minimum relevant sanitized log and software version.

### 9.3 Troubleshooting by symptom

| Symptom | Checks and next action |
| --- | --- |
| WinError 10049 in Phone station | The bind address is not assigned to this laptop. Read active Wi-Fi IPv4 again, update Orion Chat’s service address and restart/save the service. Update the APK address too. |
| APK says ground station unavailable | Confirm Phone service ready, correct laptop IP, same reachable network, and an allowed Windows Firewall entry for the project Python on the intended private network. Do not expose the service through router port forwarding. |
| Voice hangs but typed chat works | Check transcript arrival first, then Whisper cache/worker diagnostics, then Ollama. Typed chat bypasses audio upload/transcription, so it does not prove that path works. |
| Whisper loading timeout | Verify local weights and the phone worker path. Record the exception/stack trace; a direct import succeeding does not rule out a worker startup fault. |
| Model reply or connection error | Check Ollama is running, /api/tags responds and qwen2.5:3b is installed in the server’s actual model directory. |
| No robot telemetry | Verify main ESP IPv4, CONNECT ROBOT, UDP receive/firewall permissions, board power and network reachability. |
| Speech text appears but no sound | Verify XIAO IP, TCP audio test, installed Piper pair, amplifier wiring/power and matching audio format. |
| Mirrored or rotated scan/map | Check the lidar_to_robot mounting block and physical orientation; verify front/left walls before making another map. |
| Localization consistently rejected | Stop motion; check fresh full scans, correct map, geometry, mounting and environmental resemblance. Inspect System and sensor recording before changing acceptance gates. |
| Route rejected or detour fails | Check localized pose, reachable waypoint, footprint, visible obstacles and free space. A retry cannot create a physically missing passage. |
| Low-battery return unavailable | Check calibrated voltage and threshold first, then Home, localization, connection and a feasible route. |
| Keys do not drive | Select MANUAL, close modal dialogs and move keyboard focus out of text boxes. Verify connection and emergency/task state. |
| Waypoints disappear after restart | Save the map after adding waypoints or saving the mission dialog. Verify you reopen the same file. |

### 9.4 Minimal dependency checks

```powershell
& $python -m pip check
& $python -c "import PySide6, numpy, scipy; print('GUI/numerics OK')"
& $python -c "import faster_whisper, piper, onnxruntime; print('Voice imports OK')"
```

These checks verify installed imports and dependency metadata. They do not download model weights, test the network or prove physical navigation correctness. Do not run reinstall/upgrade commands repeatedly when the failure is an IP address, missing model or stale sensor stream.

## 10. Reference links

[Python virtual environments](https://docs.python.org/3.11/library/venv.html)

[Ollama for Windows](https://docs.ollama.com/windows)

[Qwen2.5 3B](https://ollama.com/library/qwen2.5:3b)

[WiFiManager](https://github.com/tzapu/WiFiManager)

[faster-whisper](https://github.com/SYSTRAN/faster-whisper)

[Piper voice model card](https://huggingface.co/rhasspy/piper-voices/blob/7f7248cb2292547173368a01e70853b8cb31e605/en/en_US/hfc_female/medium/MODEL_CARD)
