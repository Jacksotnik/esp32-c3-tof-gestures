#pragma once

// Wi-Fi station management over WiFiMulti: register one or more known networks with netAddAP(),
// then call netBegin(). The node joins whichever known AP is strongest and rejoins on a drop.
// Steady state is non-blocking — call netLoop() every loop() iteration.

void netAddAP(const char* ssid, const char* pass);
void netBegin();
void netLoop();
bool netConnected();
const char* netIp();   // dotted IPv4 of this station, or "0.0.0.0" when down

// Over-the-air updates. Brought up once the link is available and serviced from netLoop(), so the
// firmware itself can be replaced without the enclosure coming off the wall. Everything else about
// this node is already remote — the sensor settings, the frame rate, all of the presence logic —
// and this is the last thing that was not.
//
// Upload with the core's own uploader, pointing at the node's address:
//
//   espota.py -i <ip> -p 3232 -f build/.../tof_gestures.ino.bin
//
// Set OTA_PASSWORD in secrets.h to require one; without it any host on the LAN can push firmware.
void netBeginOta(const char *hostname);
