#pragma once
#include "VoiceLinkProtocol.h"

void readinessBeepBegin();
void readinessBeepReceive(const VoiceLink::Frame &frame);
void readinessBeepClear();
void readinessBeepUpdate(bool xiaoWifiOnline);
