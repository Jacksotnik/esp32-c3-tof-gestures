#pragma once
// Credentials template. Copy this file to `secrets.h` and fill in the real values.
// `secrets.h` is git-ignored so the actual credentials never get committed.

// Wi-Fi: two known networks with the same password; the node joins whichever known AP is
// in range / strongest (via WiFiMulti). Repeat the first SSID in both if you only have one.
#define WIFI_SSID_1 "YOUR_WIFI_SSID"
#define WIFI_SSID_2 "YOUR_WIFI_SSID_2"
#define WIFI_PASS   "YOUR_WIFI_PASSWORD"

// MQTT broker — the Mosquitto instance Home Assistant uses (the RPi here).
#define MQTT_HOST "192.168.10.109"
#define MQTT_PORT 1883
#define MQTT_USER "mqtt"
#define MQTT_PASS "YOUR_MQTT_PASSWORD"

// Optional. Define it and over-the-air updates ask for this password; leave it out and any host on
// the LAN can push firmware to the node.
// #define OTA_PASSWORD "choose-something"
