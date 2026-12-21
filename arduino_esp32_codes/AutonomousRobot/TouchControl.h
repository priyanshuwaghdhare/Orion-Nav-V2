#ifndef TOUCH_CONTROL_H
#define TOUCH_CONTROL_H

#include <Arduino.h>

void touchControlInit();
void touchControlUpdate();
bool touchIsPressed();
unsigned long touchHoldSeconds();

#endif
