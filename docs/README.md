# Orion-Nav V2 documentation

Follow the setup guide in order: install the Python environment, connect the robot, test manual driving, create a map, then set up autonomous navigation and phone voice control.

## Guides

- [Illustrated hardware components](Hardware_Components.md) — component images, quantities, the reused speaker, mechanical parts and fasteners.
- [Hardware wiring and pin assignments](Orion_Nav_V2_Hardware_Connections.md).

- [Setup and user guide](Setup_and_User_Guide.md) — installation commands, configuration, LiDAR orientation, Wi-Fi, mapping, localization, waypoints, missions, local AI and Android pairing.
- [PDF guide](Orion_Nav_V2_Setup_Configuration_and_Operation_Guide.pdf).
- [Editable Word guide](Orion_Nav_V2_Setup_Configuration_and_Operation_Guide.docx).

## Network architecture

![Orion-Nav V2 network architecture](assets/system_architecture.png)

The laptop, robot and Android phone share one Wi-Fi router. Dashed lines show network connections; blue arrows show communication between devices through that router. Navigation and AI run on the laptop.

The robot contains a main ESP32 for motion and sensors, and a XIAO ESP32-C3 for speaker playback. Both boards join the same network.

[Editable shared Wi-Fi diagram](assets/system_architecture.svg)

## System block diagram

![Orion-Nav V2 system block diagram](assets/control_architecture.png)

Voice interpretation, task execution, navigation and speech run on the laptop. The main ESP32 handles motors and sensors; the XIAO handles audio playback.

[Editable system diagram](assets/control_architecture.svg)

## Localization conditions

Choose a mapped starting area where the LiDAR can see several recognizable walls, corners and fixed obstacles matching the saved map. Open spaces, repetitive corridors and changed surroundings can cause localization to fail. Keep the robot still and confirm accepted localization before autonomous navigation.

## Android application

Download the APK from this repository’s Releases section. Android source code is not included. Pair it through Orion Chat on the ground station after the laptop setup is complete.

