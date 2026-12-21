#pragma once

void voiceCompanionBegin();
void voiceCompanionEnableProvisioning();
void voiceCompanionUpdate();
void voiceCompanionReset();

const char *voiceCompanionStatus();
void voiceCompanionFormatIp(char *output, unsigned int size);

// Reports to the XIAO; does not generate sound on the main board.
void voiceCompanionSetReadiness(bool calibrationReady, bool wifiOnline);
