#ifndef ROBOT_DISPLAY_H
#define ROBOT_DISPLAY_H

// OLED display is a status-only peripheral. It never controls the robot.
void robotDisplayInit();
void robotDisplayUpdate();
void robotDisplayShowSetup();
void robotDisplayShowReset();

#endif
