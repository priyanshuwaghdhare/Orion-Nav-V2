# Orion-Nav V2 hardware components

[Project overview](../README.md) · [Wiring and pin assignments](Orion_Nav_V2_Hardware_Connections.md) · [Arduino setup](../arduino_esp32_codes/README.md) · [CAD files](../cad)

Orion-Nav V2 uses a main ESP32 for motion and sensors and a Seeed Studio XIAO ESP32-C3 for audio playback. Mapping, localization, path planning and local AI run on the laptop through the Python ground station. The robot is built without ROS or Raspberry Pi.

The images below are supplied component references. Board layouts and purchased variants may differ; use the board labels and the wiring guide when connecting the actual hardware.

## Component list

| Component | Quantity | Main role |
| --- | --- | --- |
| ESP32 Dev Module, classic 38-pin | 1 | Main robot controller |
| Seeed Studio XIAO ESP32-C3 | 1 | Wi-Fi audio playback controller |
| LDROBOT STL-19P / D500 LiDAR | 1 | Range scans |
| MPU6050 | 1 | Inertial measurements |
| 1.3-inch OLED | 1 | Status display |
| TTP223 touch sensor | 1 | Saved Wi-Fi credential reset |
| N20 geared motor with encoder | 2 | Differential drive and feedback |
| Drive wheel | 2 | Traction |
| N20 motor holder | 2 | Motor mounting |
| Ball caster wheel | 2 | Passive chassis support |
| TB6612FNG dual motor driver | 1 | Independent left/right motor drive |
| MAX98357A amplifier | 1 | Speaker output |
| Reused speaker driver and enclosure | 1 | Speech and sound playback |
| Battery assembly | 1 pack, three cells | Approximately 12 V supply; 3.7 V, 2200 mAh per cell |
| 12 V-to-5 V buck converter | 1 | Regulated electronics supply |
| Power toggle switch | 1 | Main power switching |
| M2 × 6 mm screws | As required | Assembly fastening |
| M2 hex nuts | As required | Through-bolted fastening |
| M2 brass inserts, 4 mm long | 11 | Threads in printed parts |
| Printed chassis and battery enclosure | 1 set | Mechanical structure |

## Controllers and sensors

### ESP32 Dev Module

<img src="assets/hardware/esp32-dev-module.webp" alt="ESP32 Dev Module reference" width="240">

**Quantity:** 1. Classic 38-pin main controller for motor control, encoder feedback, sensor acquisition and communication with the laptop.

### Seeed Studio XIAO ESP32-C3

<img src="assets/hardware/xiao-esp32c3.webp" alt="Seeed Studio XIAO ESP32-C3 reference" width="240">

**Quantity:** 1. Dedicated audio controller. Receives speech audio from the laptop over Wi-Fi and sends digital audio to the amplifier through I2S.

### LDROBOT STL-19P / D500 LiDAR

<img src="assets/hardware/lidar-reference.webp" alt="LDROBOT STL-19P / D500 LiDAR reference" width="240">

**Quantity:** 1. Provides range scans for mapping, localization and obstacle detection. Mounted above the chassis midpoint. The supplied dimension image is a mechanical reference; confirm dimensions against the actual sensor before changing the mount.

### MPU6050 IMU

<img src="assets/hardware/mpu6050.webp" alt="MPU6050 IMU reference" width="240">

**Quantity:** 1. Provides inertial measurements for the robot. Connected to the main controller through I2C.

### OLED display

<img src="assets/hardware/oled-display.webp" alt="OLED display reference" width="240">

**Quantity:** 1. 1.3-inch, white, four-pin display for robot status and network addresses. The firmware uses a 128 × 64 display configuration; the display controller must match the selected firmware configuration.

### TTP223 touch sensor

<img src="assets/hardware/ttp223-touch.webp" alt="TTP223 touch sensor reference" width="240">

**Quantity:** 1. Resets saved Wi-Fi SSID and password through the firmware setup-reset function. Hold for five seconds and release while the robot is stationary, as described in the wiring guide.

## Drive and mechanical support

### N20 geared motor with encoder

<img src="assets/hardware/n20-encoder-motor.webp" alt="N20 geared motor with encoder reference" width="240">

**Quantity:** 2. 12 V geared drive motors, one for each side. Encoder feedback supports per-wheel speed control and wheel odometry. The original build uses approximately 200 rpm motors.

### Drive wheel

<img src="assets/hardware/drive-wheel.webp" alt="Drive wheel reference" width="240">

**Quantity:** 2. Wheels fitted to the N20 motor shafts. The original navigation configuration uses a 34 mm wheel diameter.

### N20 motor holder

<img src="assets/hardware/n20-motor-holder.webp" alt="N20 motor holder reference" width="240">

**Quantity:** 2. Secures each drive motor to the printed chassis.

### Ball caster wheel

<img src="assets/hardware/ball-caster.webp" alt="Ball caster wheel reference" width="240">

**Quantity:** 2. Provides passive support for the differential-drive chassis. The two N20-driven wheels provide propulsion and steering.

### TB6612FNG dual motor driver

<img src="assets/hardware/tb6612fng-motor-driver.webp" alt="TB6612FNG dual motor driver reference" width="240">

**Quantity:** 1. Drives the left and right motors independently using direction and PWM signals from the main ESP32. It is a separate component from the MAX98357A audio amplifier. See the [wiring guide](Orion_Nav_V2_Hardware_Connections.md) for motor supply, logic supply, direction, PWM and standby connections.

## Audio system

### MAX98357A I2S amplifier

<img src="assets/hardware/max98357a-amplifier.webp" alt="MAX98357A I2S amplifier reference" width="240">

**Quantity:** 1. Converts digital audio from the XIAO ESP32-C3 into an amplified signal for the speaker driver.

### Repurposed speaker and enclosure

<img src="assets/hardware/reused-speaker.webp" alt="Repurposed speaker and enclosure reference" width="240">

**Quantity:** 1. A small Bluetooth speaker was disassembled, its Bluetooth circuit removed, and two wires soldered directly to the speaker driver. The original enclosure was reassembled and the driver connected to the MAX98357A output. Audio playback uses this wired connection.

The Bluetooth electronics are no longer part of the robot audio path. Speaker impedance and power rating are not confirmed in this guide; use the markings or specifications of the actual driver.

Connect the two driver wires to the amplifier's two speaker output terminals. Neither output terminal connects to ground. See the [MAX98357A speaker-output reference](https://learn.adafruit.com/adafruit-max98357-i2s-class-d-mono-amp/pinouts#speaker-output).

## Power components

### Battery assembly

<img src="assets/hardware/battery-holder.webp" alt="Battery assembly reference" width="240">

**Quantity:** 1 pack containing three cells. Each cell is rated **3.7 V nominal, 2200 mAh**. The assembled pack is described as approximately **12 V**. Three cells in series (3S) give **11.1 V nominal** and retain a capacity of **2200 mAh**; series connection adds voltage, not capacity.

Cell chemistry, protection circuitry and charging arrangement are not specified here. The approximately 12 V description is a supply class, not an exact voltage throughout discharge.

### 12 V-to-5 V buck converter

<img src="assets/hardware/buck-converter.webp" alt="12 V-to-5 V buck converter reference" width="240">

**Quantity:** 1. REES52-style step-down module used to provide the regulated 5 V supply. Follow the wiring guide for distribution and the logic supply required by each board.

### Power toggle switch

<img src="assets/hardware/power-switch.webp" alt="Power toggle switch reference" width="240">

**Quantity:** 1. Main power switching for the robot assembly. Select the switch rating for the actual battery voltage and load.

## Assembly fasteners

### M2 × 6 mm screws

<img src="assets/hardware/m2-screws.webp" alt="M2 × 6 mm screws reference" width="240">

**Quantity:** As required. Used throughout the mechanical assembly. The length is 6 mm; the total screw count was not recorded.

### M2 hex nuts

<img src="assets/hardware/m2-hex-nuts.webp" alt="M2 hex nuts reference" width="240">

**Quantity:** As required. Used where through-bolted joints require a nut. The total nut count was not recorded.

### M2 × 4 mm brass inserts

<img src="assets/hardware/m2-brass-inserts.webp" alt="M2 × 4 mm brass inserts reference" width="240">

**Quantity:** 11. Threaded brass inserts used in the printed parts. M2 is the thread size and 4 mm is the insert length; the outside diameter is not specified.

## Printed structure and assembly

The [STL folder](../cad/stl) contains the base, middle stage, top stage, top, battery case and battery-case lid. The [complete STEP assembly](../cad/step/nav-robot.step.zip) provides the mechanical layout.

The assembled robot uses two encoder motors, two drive wheels, two motor holders and two ball casters. M2 × 6 mm screws, M2 hex nuts and eleven M2 brass inserts with a 4 mm length secure the assembly. Check screw engagement and insert outside diameter against the actual printed parts before purchasing replacements.

The original wheel-centre track width is 123 mm. Encoder calibration is 1053 counts on the left and 1054 on the right per wheel revolution using channel-A rising edges. These are build-specific calibration values and should be measured again when motors, wheels or mounts change.

## Electrical integration

Use the [hardware connection guide](Orion_Nav_V2_Hardware_Connections.md) for the full pin map, battery divider, grounding, power distribution and capacitor connections. It also covers the UART connection between the main ESP32 and XIAO, the XIAO I2S connection to the amplifier, and Wi-Fi reset operation.

The buck converter supplies the regulated 5 V rail. Signal and logic supply voltages must follow the individual board requirements in the wiring guide. Keep the main controller and audio-controller sketches together with their supporting files when following the [Arduino setup instructions](../arduino_esp32_codes/README.md).

