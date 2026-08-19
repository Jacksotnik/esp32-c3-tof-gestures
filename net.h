#pragma once

// Wi-Fi station management over WiFiMulti: register one or more known networks with netAddAP(),
// then call netBegin(). The node joins whichever known AP is strongest and rejoins on a drop.
// Steady state is non-blocking — call netLoop() every loop() iteration.

void netAddAP(const char* ssid, const char* pass);
void netBegin();
void netLoop();
bool netConnected();
const char* netIp();   // dotted IPv4 of this station, or "0.0.0.0" when down
