#include <Arduino.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <ArduinoOTA.h>

#include "net.h"

static WiFiMulti s_wifiMulti;
static bool s_wasConnected = false;
static unsigned long s_lastRunMs = 0;
static String s_ip = "0.0.0.0";

static const unsigned long RECONNECT_EVERY_MS = 5000;

void netAddAP(const char* ssid, const char* pass) {
    s_wifiMulti.addAP(ssid, pass);
    Serial.printf("wifi: known AP \"%s\"\n", ssid);
}

void netBegin() {
    WiFi.persistent(false);     // don't wear the flash re-storing credentials each boot
    WiFi.mode(WIFI_STA);
    // Modem sleep: the radio parks between beacons and wakes to listen, cutting the station's
    // idle draw several-fold while staying associated, LWT and all. It costs a little latency on
    // inbound packets, which this node never notices — everything it cares about it publishes
    // outbound, and nothing in the gesture path waits on the network. What it buys is current, in
    // a sealed box where the sensor's VCSEL and the strip are competing for the same USB budget.
    WiFi.setSleep(true);

    Serial.println("wifi: connecting (WiFiMulti picks the strongest known AP)...");
    s_wifiMulti.run();          // first attempt: scan + join (may take a couple of seconds)
    s_lastRunMs = millis();
}

void netBeginOta(const char *hostname) {
    ArduinoOTA.setHostname(hostname);

#ifdef OTA_PASSWORD
    ArduinoOTA.setPassword(OTA_PASSWORD);
#endif

    // An update takes over the loop entirely, which also stops the strip and the sensor reads. That
    // is fine and expected; what is not fine is finding out from silence, hence the logging.
    ArduinoOTA.onStart([]() {
        Serial.println("ota: update starting, everything else stops here");
    });

    ArduinoOTA.onEnd([]() {
        Serial.println("ota: written, rebooting");
    });

    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("ota: failed with error %u\n", error);
    });

    ArduinoOTA.begin();

    Serial.printf("ota: listening as \"%s\" on port 3232%s\n", hostname,
#ifdef OTA_PASSWORD
                  ", password required");
#else
                  ", no password set");
#endif
}

void netLoop() {
    bool connected = WiFi.status() == WL_CONNECTED;

    // Log the up/down edges once, and cache the IP + SSID while the link is up.
    if (connected && !s_wasConnected) {
        s_ip = WiFi.localIP().toString();
        Serial.printf("wifi: connected to \"%s\", ip=%s rssi=%d dBm\n",
                      WiFi.SSID().c_str(), s_ip.c_str(), WiFi.RSSI());
    } else if (!connected && s_wasConnected) {
        s_ip = "0.0.0.0";
        Serial.println("wifi: link lost");
    }
    s_wasConnected = connected;

    // While down, re-run WiFiMulti on a throttle: it re-scans and rejoins the strongest known
    // AP. run() scans when disconnected (can block briefly), so we don't call it every iteration.
    if (!connected && millis() - s_lastRunMs >= RECONNECT_EVERY_MS) {
        s_lastRunMs = millis();
        s_wifiMulti.run();
    }

    if (connected) {
        ArduinoOTA.handle();
    }
}

bool netConnected() {
    return WiFi.status() == WL_CONNECTED;
}

const char* netIp() {
    return s_ip.c_str();
}
