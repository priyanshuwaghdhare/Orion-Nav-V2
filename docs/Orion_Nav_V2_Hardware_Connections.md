# Orion-Nav V2 Hardware Connections

38-pin ESP32 Dev Module and Seeed Studio XIAO ESP32-C3

Hardware wiring guide, version 1.0. Prepared for the Orion-Nav V2 open-source project by Priyanshu Waghdhare. Firmware reference: AutonomousRobot(2).zip and OrionVoiceC3(1).zip, audited 20 December 2026.

Use the GPIO labels printed on your board. The main controller has 38 header pins; GPIO numbers are not physical header positions. This guide covers a classic ESP32-WROOM development board. A different ESP32 family or a WROVER variant may reserve pins used here. No connection images are included; photographs and CAD views can be added separately.

## 1. Power distribution

The robot uses a nominal 12 V battery rail and a REES52 12 V-to-5 V, advertised 5 A buck converter. The motor supply and battery measurement connect to the buck INPUT side. The regulated output feeds the 5 V electronics rail. A 3.3 V logic branch is also required; a 5 V power source does not make ESP32 GPIOs 5 V tolerant.

### 1.1 Battery-side connections

With the battery and all USB cables disconnected, make these connections. Use a suitably rated main switch and fuse in the battery-positive lead; select the fuse and wire size for the measured load and motor stall current.

| From | Connect to | Purpose |
| --- | --- | --- |
| Switched battery positive, nominal 12 V | Buck IN+ | Input power for the converter |
| Same battery-positive node | TB6612FNG VM | Motor power, before the buck |
| Same battery-positive node | Upper 30 kOhm divider resistor | Measure the battery, not the 5 V rail |
| Battery negative | Buck IN- and common GND | Shared reference and return |
| Common GND | Driver GND, MCU GNDs, sensor and amplifier GNDs | Common signal reference |

Run the motor-current return directly back to the power-distribution ground. Avoid routing motor current through a thin MCU jumper or a breadboard signal rail. Keep the divider ground and logic wiring away from high-current motor loops.

### 1.2 Buck converter connections

| Buck terminal | Connection |
| --- | --- |
| IN+ | Switched battery positive |
| IN- | Battery negative / common GND |
| OUT+ | Regulated 5 V distribution rail |
| OUT- | Common GND |
| USB-A output | Optional 5 V output for a suitable load; not an input |

Identify IN and OUT from the module's silkscreen, not its position in a photograph. Do not assume the USB connector or one end of the board identifies the input. Measure OUT+ relative to OUT- before connecting electronics. Target a stable nominal 5 V; do not use a fast-charge output that can change to 9 V or 12 V. The pictured module is treated as the user's fixed-output converter, not as a verified IC or SKU identification.

The advertised 5 A rating applies to the module under its specified conditions, not automatically to a USB connector, thin wire or enclosed installation. Check loaded voltage and temperature. Keep the bare underside insulated from metal and provide ventilation. Do not feed the main ESP32 or XIAO directly from the raw 12 V rail.

### 1.3 Capacitors at the buck output

Add the following as a practical starting point; the module's own capacitors remain fitted. These are supplementary design recommendations, not a claim about the capacitors already installed in the robot.

| Part | Starting value and rating | Placement and polarity |
| --- | --- | --- |
| Output bulk capacitor | 470 microfarad, 16 V electrolytic, preferably low ESR | Across OUT+ and OUT-, close to the buck/distribution point; positive to +5 V, striped negative lead to GND |
| High-frequency bypass | 100 nanofarad / 0.1 microfarad ceramic, rated at least 16 V | In parallel across the same +5 V and GND nodes; no polarity |
| Local module decoupling | Keep existing onboard bypass capacitors | Close to each module; do not remove them |

The capacitors connect across the supply, not in series with it. Keep leads short. If load transients remain, a 1000 microfarad, 16 V bulk capacitor can be evaluated in place of the 470 microfarad part, provided the converter starts reliably with the added capacitance. Verify operation; capacitance cannot compensate for an undersized supply, bad connector or excessive cable resistance. Discharge the rail before reconnecting headers.

### 1.4 Which rail powers each device?

| Device / terminal | Supply connection | Qualification |
| --- | --- | --- |
| TB6612FNG VM | Battery-side nominal 12 V | Motor supply; never confuse VM with VCC |
| TB6612FNG VCC | Main ESP32 3V3 | Logic supply for direct 3.3 V GPIO control |
| Main ESP32 5V/VIN header | Buck 5 V rail and common GND | Check the board label; never the 3V3 pin |
| XIAO ESP32-C3 5V input | Buck 5 V through the external-input diode described below | Never the BAT pads or a GPIO |
| STL-19P P5V | Buck 5 V rail | See the LiDAR connector table |
| MAX98357A VIN | Buck 5 V rail | Speaker power comes from the amplifier |
| TTP223 VCC | 3.3 V logic branch | OUT connects directly to an ESP32 input |
| MPU6050 / OLED VCC | Supply accepted by the exact breakout | I2C pull-ups must be 3.3 V on the ESP32 side |
| Motor encoder VCC | Supply specified by its encoder module | A/B signals must be 3.3 V-compatible; see Section 3 |

For the TB6612FNG, the guaranteed HIGH-input threshold is 0.7 times VCC. At VCC = 5 V that is 3.5 V, above an ESP32's nominal 3.3 V HIGH. Use VCC = 3.3 V for this direct wiring. Its VM operating limit is 13.5 V; verify the battery's fully charged voltage and motor current against the driver ratings. See the [Toshiba TB6612FNG datasheet](https://toshiba.semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660).

For the main ESP32, use one power path at a time: external 5 V or powered USB, unless the exact board provides verified isolation. See [Espressif's DevKitC power guidance](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html#power-supply-options).

For external power at the XIAO 5V pad, follow Seeed's diode guidance: regulated supply to diode anode; diode cathode, marked end, to the XIAO 5V pad. Use a suitable low-drop Schottky diode and check voltage at the board under load. For initial programming, disconnect the external supply and use USB. See the [XIAO ESP32-C3 power and pin reference](https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/).

## 2. Motor driver: TB6612FNG

Channel A drives the robot's left motor; channel B drives the right motor. Left and right are defined while looking in the robot's forward direction. The module labels below refer to breakout terminals, not the IC's package-pin numbers.

| TB6612FNG terminal | Connection | Function |
| --- | --- | --- |
| VM | Battery-side nominal 12 V | Motor supply |
| VCC | ESP32 3V3 | Logic supply |
| GND | Common GND | Power and signal return |
| STBY | ESP32 GPIO13 | Standby control |
| AIN1 | ESP32 GPIO26 | Left direction input 1 |
| AIN2 | ESP32 GPIO27 | Left direction input 2 |
| PWMA | ESP32 GPIO25 | Left PWM |
| BIN1 | ESP32 GPIO16 | Right direction input 1 |
| BIN2 | ESP32 GPIO17 | Right direction input 2 |
| PWMB | ESP32 GPIO14 | Right PWM |
| AO1 / AO2 | Left motor's two motor leads | Driver channel A output |
| BO1 / BO2 | Right motor's two motor leads | Driver channel B output |

Do not tie STBY permanently HIGH when reproducing the firmware-controlled connection. Keep driver bypass capacitors close to the module; Toshiba's application circuit uses 10 microfarad and 0.1 microfarad bypasses on each supply. Check what the breakout already includes.

The firmware reverses right-motor polarity relative to the left because of the mirrored installation. Test with wheels raised: positive wheel commands should move both wheels forward. If one runs backward, disconnect power before swapping that motor's two output leads or deliberately changing its polarity mapping. Verify encoder signs afterwards.

## 3. Wheel encoders

Motor power leads go to the driver outputs. Encoder VCC, GND and A/B are separate signal connections; do not connect encoder VCC to the 12 V motor supply.

| Encoder signal | Main ESP32 pin | Firmware use |
| --- | --- | --- |
| Left A | GPIO32 | Rising-edge interrupt |
| Left B | GPIO33 | Direction reading |
| Right A | GPIO34 | Rising-edge interrupt |
| Right B | GPIO35 | Direction reading |
| Encoder GND | Common GND | Shared reference |

Use the encoder manufacturer's required supply. If the encoder is rated to work at 3.3 V, a 3.3 V supply can provide compatible logic directly. If it requires 5 V, supply it from the buck rail and ensure A/B are translated to 3.3 V-compatible levels. For genuinely open-collector outputs, suitable external pull-ups to 3.3 V may be used if no onboard pull-ups force a higher voltage. A driven 5 V output needs appropriate level translation. Do not assume wire colours identify the signals.

GPIO34 and GPIO35 have no internal pull-ups; the supplied sketch configures all encoder pins as INPUT. Confirm the encoder's output type and idle levels. Current calibration is 1053 left and 1054 right counts per wheel revolution, counting only channel-A rising edges. The right encoder's sign mapping is reversed in WheelFeedback.cpp. Recalibrate if encoder, gearing or counting mode changes. See the [ESP32 GPIO restrictions](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf).

## 4. LiDAR: LDROBOT STL-19P / D500 kit

The purchased unit is the LDROBOT STL-19P sensor supplied as the D500 kit. The project uses its one-way UART output directly. The kit's USB adapter is not required for this connection. Product link: [Robu D500 / STL-19P listing](https://robu.in/product/ldrobot-dtof-lidar-stl-19p-360-omni-directional-lidar/).

The manufacturer's four-pin connector allocation is below. Pin numbers must be identified using the connector orientation in its datasheet; do not count left-to-right from an arbitrary cable view.

| LiDAR connector pin | Signal | Connect to |
| --- | --- | --- |
| 1 | TX, sensor data output | Main ESP32 GPIO18, UART2 RX |
| 2 | PWM, motor-control input | Common GND for internal speed regulation |
| 3 | GND | Common GND |
| 4 | P5V | Buck 5 V rail |

With external speed control unused, PWM must be grounded. The supplied firmware assigns no LiDAR PWM output. UART is 230400 baud, 8 data bits, 1 stop bit, no parity, no flow control; there is no sensor RX wire to connect. The sensor uses nominal 5 V power, with a specified 4.5-5.5 V input range and nominal 3.3 V UART levels. These interface details are from the [LDROBOT STL-19P datasheet, Sections 3.2 and 5.3-5.4](https://robu-prod-media.s3.ap-south-1.amazonaws.com/uploads/2024/02/1896798-D500-KIT-LDROBOT_STL-19P_Datasheet.pdf).

Keep the scan window unobstructed and secure the cable away from rotating parts. The original robot places the LiDAR above the midpoint between the drive wheels. If that mounting position or orientation changes, the Python-side sensor transform must be checked during the software audit.

## 5. MPU6050, OLED and touch reset

### 5.1 Shared I2C wiring

| Device terminal | Main ESP32 connection |
| --- | --- |
| MPU6050 SDA | GPIO21 |
| MPU6050 SCL | GPIO22 |
| OLED SDA | Same GPIO21 node |
| OLED SCL | Same GPIO22 node |
| MPU6050 GND and OLED GND | Common GND |
| MPU6050 AD0, if exposed and configurable | LOW / GND for address 0x68 |

Use the supply voltage specified for each breakout's VCC or VIN terminal. A regulator-equipped 5 V-compatible MPU6050 board may accept the 5 V rail; the bare MPU6050 does not. A compatible OLED can be powered at 3.3 V. If a module is supplied at 5 V, verify its SDA/SCL pull-ups are on a 3.3 V-compatible rail, or use a proper I2C level shifter. Never attach a 5 V-pulled I2C bus directly to the ESP32.

The firmware starts this shared bus at 400 kHz. MPU6050 address is 0x68. The OLED is 128 x 64, defaults to SSD1306, and is detected at 0x3C or 0x3D. Select ORION_OLED_SH1106 = 1 only for an SH1106 display. MPU interrupt, XDA and XCL pins are not used by these sketches. Avoid adding duplicate strong pull-ups when both breakouts already have them.

### 5.2 TTP223 touch module

| TTP223 terminal | Connect to |
| --- | --- |
| VCC | Main ESP32 3V3 |
| GND | Common GND |
| OUT | Main ESP32 GPIO36, often labelled VP |

Configure the module for momentary, active-HIGH output. GPIO36 is used as a digital input; this is not the ESP32's native capacitive-touch feature. With the robot stationary, touch for five seconds and release to reset Wi-Fi. The main board clears its network setup, asks the XIAO to clear its credentials, and reboots. A stuck-HIGH input at startup is ignored until a release is seen.

## 6. Main ESP32 to XIAO UART

| Main 38-pin ESP32 | XIAO ESP32-C3 terminal |
| --- | --- |
| GPIO23, Serial1 TX | D7 / GPIO20, Serial1 RX |
| GPIO19, Serial1 RX | D6 / GPIO21, Serial1 TX |
| GND | GND |

Use crossed TX-to-RX wiring, 115200 baud, 8N1, with 3.3 V logic. GPIO21 on the main board is I2C SDA; GPIO21 on the XIAO is UART TX. They are different boards and are not wired to each other by matching GPIO number.

Only the main board runs WiFiManager. It sends credentials and readiness information over this link. The XIAO keeps Wi-Fi credentials in RAM. Keep the same VoiceLinkProtocol.h version in both sketches. Do not apply 5 V to either board's UART pins.

## 7. XIAO, MAX98357A and speaker

| MAX98357A terminal | Connection |
| --- | --- |
| VIN | Buck 5 V rail |
| GND | Common GND |
| BCLK | XIAO D2 / GPIO4 |
| LRC / LRCLK / WS | XIAO D3 / GPIO5 |
| DIN | XIAO D4 / GPIO6 |
| SPK+ / OUT+ | Speaker positive |
| SPK- / OUT- | Speaker negative |

The fitted speaker is 4 ohm, 5 W. Neither speaker terminal goes to common GND: the amplifier has bridge outputs. No MCLK is required. GAIN and SD/EN are not controlled by the firmware; retain a documented enabled-mode arrangement for the exact breakout. A standard breakout normally provides an SD pull-up. Grounding SD disables it. Use the [MAX98357A breakout pin guide](https://learn.adafruit.com/adafruit-max98357-i2s-class-d-mono-amp/pinouts) to verify the module's gain and enable connections.

The XIAO receives laptop audio on TCP port 8765 as 22050 Hz, signed 16-bit mono PCM using ORI1 framing. It sends the same samples to both I2S channels. Startup playback consists of the two embedded sounds separated by two seconds; it waits for successful main-board calibration and both Wi-Fi connections. No external buzzer or main-board GPIO2 status LED is required.

Mount the speaker by its rigid frame, with its cone and surround unobstructed and its front facing a suitable opening. Tape must not restrain the cone. Disconnect all power before removing or reseating amplifier headers, then check each label and pin alignment before powering up.

## 8. Battery voltage divider

The divider measures the unregulated battery input, at the same battery-side node that feeds buck IN+ and driver VM. Do not connect it to the regulated 5 V output: that would measure the converter, not the battery.

| Element | Connection / value in current firmware |
| --- | --- |
| R1, upper resistor | 30 kOhm from battery-side positive to midpoint |
| R2, lower resistor | 10 kOhm from midpoint to common GND |
| Divider midpoint | Main ESP32 GPIO39, often labelled VN |
| Divider ratio | (30000 + 10000) / 10000 = 4.0 |
| Calibration multiplier | 1.000 initially |

Use 1% resistors and verify the actual values. A 0.25 W rating is ample for this divider at the stated battery voltage. R1 is the upper resistor and R2 is the resistor to ground; do not swap them. GPIO39 connects only to the midpoint, never directly to battery positive.

The firmware estimate is Vbattery = Vadc x 4.0 x calibration factor. Set BATTERY_R1, BATTERY_R2 and BATTERY_CALIBRATION_FACTOR in RobotConfig.h to match the fitted parts and a multimeter reading.

Measurement headroom: a fully charged 3S LiPo at 12.6 V gives 3.15 V at this midpoint. Espressif lists about 3.1 V as the classic ESP32 upper measurable range at 11 dB attenuation, so full-charge readings can lose accuracy. The current 30 kOhm / 10 kOhm wiring is recorded accurately here; review headroom for a rebuild. For example, 33 kOhm / 10 kOhm would give approximately 2.93 V at 12.6 V, but requires BATTERY_R1 = 33000 and a ratio of 4.3 in the matching firmware calculation. Do not change one without the other. See the [ESP32 ADC range reference](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html).

## 9. Main ESP32 quick pin reference

These are the GPIOs used by the audited 38-pin main-board sketch. Use the printed aliases shown where available; their physical position can differ between clones.

| Main board label | Connection |
| --- | --- |
| IO13 / GPIO13 | TB6612FNG STBY |
| IO26 / GPIO26 | AIN1, left motor |
| IO27 / GPIO27 | AIN2, left motor |
| IO25 / GPIO25 | PWMA, left motor |
| IO16 / GPIO16 | BIN1, right motor |
| IO17 / GPIO17 | BIN2, right motor |
| IO14 / GPIO14 | PWMB, right motor |
| IO32 / GPIO32 | Left encoder A |
| IO33 / GPIO33 | Left encoder B |
| IO34 / GPIO34 | Right encoder A |
| IO35 / GPIO35 | Right encoder B |
| IO21 / GPIO21 | Shared MPU6050 and OLED SDA |
| IO22 / GPIO22 | Shared MPU6050 and OLED SCL |
| IO18 / GPIO18 | STL-19P TX into UART2 RX |
| IO23 / GPIO23 | TX to XIAO D7 / GPIO20 |
| IO19 / GPIO19 | RX from XIAO D6 / GPIO21 |
| VN / GPIO39 | Battery-divider midpoint |
| VP / GPIO36 | TTP223 OUT |
| GPIO2 | Unused by the current firmware |

Keep UART0/USB available for programming and diagnostics. Do not use GPIO6-11 as spare pins on the classic ESP32-WROOM board; they serve its flash. GPIO34-39 are input-only. This mapping also needs GPIO16/17 available, so do not substitute a module that reserves them for PSRAM without redesigning the wiring.

## 10. First-power and wiring checks

1. Disconnect battery and USB. Confirm each board model, terminal label, connector orientation and ground connection. Check that no 12 V branch reaches a logic or amplifier power pin.
2. Check capacitor polarity and resistor values. Power the buck alone and measure its output. Then disconnect power before adding the electronics.
3. Connect the 5 V rail and 3.3 V logic branches. Verify the rails at the actual modules, including the XIAO after its input diode. Check sensor output levels before attaching them to GPIOs.
4. Upload the matching main and XIAO sketches using the established Arduino-ESP32 setup. Use a single verified power path during USB programming. Keep both VoiceLinkProtocol.h files matched.
5. With wheels raised and no motion command active, start the robot and hold it still for gyro calibration. Configure Wi-Fi through the main board if needed. Confirm the OLED shows both IP addresses and the startup sounds play once when ready.
6. Confirm the LiDAR rotates with PWM grounded and produces scans on GPIO18. Check that the scan plane is unobstructed and the ground-station orientation matches the mount.
7. Turn each wheel forward manually and check positive encoder counts. Test low-speed forward commands with wheels raised. Verify motor and encoder signs before putting the robot on the floor.
8. Compare displayed battery voltage with a multimeter, first at rest and then under load. Check for 5 V rail droop, hot connectors, supply resets or distorted audio before autonomous operation.

## 11. Calibration values for other builders

The pin map alone does not make a different chassis drive correctly. Record and calibrate these values for each build; matching Python-side values will be checked in the next audit.

| Setting | Prototype value | Firmware location |
| --- | --- | --- |
| Wheel diameter | 34 mm | RobotConfig.h |
| Wheel-centre track width | 123 mm | RobotConfig.h |
| Left / right counts per wheel revolution | 1053 / 1054, A rising-edge counting | RobotConfig.h |
| PID Kp / Ki / Kd | 0.8 / 0 / 0 | PIDConfig.h |
| Motor feed-forward calibration | Separate 20-point RPM/PWM tables | SpeedController.cpp |
| Maximum target | 150 RPM | SpeedController.cpp |
| Acceleration / deceleration | 60 / 80 RPM/s | SpeedController.cpp |
| PWM frequency / resolution | 1000 Hz / 8 bit | RobotConfig.h |
| Battery divider and calibration | 30 kOhm / 10 kOhm; factor 1.000 | RobotConfig.h |
| OLED controller | SSD1306 default; SH1106 selectable | RobotConfig.h |

MOTOR_GEAR_RATIO = 150 and MOTOR_RATED_RPM = 200 are declared metadata in the supplied sketch and are not referenced elsewhere in it. Changing them alone does not alter active control. Re-measure encoder counts and feed-forward tables for different motors, gearing or supply conditions.

Software installation, local LLM setup and CAD assembly are documented separately. Match those instructions to the firmware version used for this pin map.
