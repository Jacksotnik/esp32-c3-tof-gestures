#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#include "config.h"
#include "net.h"
#include "ha_mqtt.h"

// --- Home Assistant MQTT Discovery layout ---
// One HA device groups the entities. The node id is derived from the chip MAC, so it is stable
// across reboots (HA re-attaches to the same entities) and unique per board. Same shape as the
// meteo_ha node on this broker.
static const char *DISCOVERY_PREFIX = "homeassistant";
static const char *ONLINE = "online";
static const char *OFFLINE = "offline";

static WiFiClient wifiClient;
static PubSubClient mqtt(wifiClient);

static String nodeId;          // e.g. "esp32c3_tofgest_a1b2c3"
static String stateTopic;      // "<nodeId>/state"
static String gestureTopic;    // "<nodeId>/gesture"
static String availTopic;      // "<nodeId>/availability"

static unsigned long lastAttemptMs = 0;
static const unsigned long RECONNECT_EVERY_MS = 5000;

static PresenceState lastState = {false, -1};
static String lastGesture = "none";
static uint32_t gestureCount = 0;

static String macSuffix() {
    uint64_t mac = ESP.getEfuseMac();              // 48-bit, unique per chip
    uint32_t low = (uint32_t)(mac & 0xFFFFFF);     // low 24 bits -> 6 hex chars

    char buf[7];
    snprintf(buf, sizeof(buf), "%06x", low);

    return String(buf);
}

static void addDevice(JsonDocument &doc) {
    JsonObject device = doc["device"].to<JsonObject>();
    JsonArray identifiers = device["identifiers"].to<JsonArray>();

    identifiers.add(nodeId);

    device["name"] = "ESP32-C3 ToF Gestures";
    device["manufacturer"] = "Espressif";
    device["model"] = "ESP32-C3 SuperMini + VL53L5CX";
    device["sw_version"] = FIRMWARE_VERSION;
}

static void publishOneDiscovery(const char *component, const char *key, JsonDocument &doc) {
    doc["unique_id"] = nodeId + "_" + key;
    doc["state_topic"] = stateTopic;
    doc["availability_topic"] = availTopic;
    doc["payload_available"] = ONLINE;
    doc["payload_not_available"] = OFFLINE;

    addDevice(doc);

    String topic = String(DISCOVERY_PREFIX) + "/" + component + "/" + nodeId + "/" + key + "/config";

    char payload[768];
    size_t length = serializeJson(doc, payload, sizeof(payload));

    bool ok = mqtt.publish(topic.c_str(), (const uint8_t *)payload, length, true);

    Serial.printf("mqtt: discovery %s -> %s\n", key, ok ? "ok" : "FAILED");
}

static void publishDiscovery() {
    {
        JsonDocument doc;
        doc["name"] = "Presence";
        doc["device_class"] = "occupancy";
        doc["value_template"] = "{{ value_json.presence }}";
        doc["payload_on"] = "ON";
        doc["payload_off"] = "OFF";

        publishOneDiscovery("binary_sensor", "presence", doc);
    }

    {
        JsonDocument doc;
        doc["name"] = "Distance";
        doc["device_class"] = "distance";
        doc["unit_of_measurement"] = "mm";
        doc["state_class"] = "measurement";
        // An empty field of view has no distance at all; it must read unknown rather than hold the
        // last value, which would look like something is still standing there.
        doc["value_template"] =
            "{{ value_json.distance if value_json.distance is not none else 'unknown' }}";

        publishOneDiscovery("sensor", "distance", doc);
    }

    {
        JsonDocument doc;
        doc["name"] = "Last gesture";
        doc["icon"] = "mdi:gesture-swipe";
        doc["value_template"] = "{{ value_json.gesture }}";
        // The same gesture repeated is still news, so the count rides along as an attribute and
        // gives automations something that always changes.
        doc["json_attributes_topic"] = stateTopic;
        doc["json_attributes_template"] = "{{ {'count': value_json.gesture_count} | tojson }}";

        publishOneDiscovery("sensor", "gesture", doc);
    }
}

static void publishState() {
    JsonDocument doc;

    doc["presence"] = lastState.present ? "ON" : "OFF";

    if (lastState.distanceMm < 0) {
        doc["distance"] = nullptr;
    } else {
        doc["distance"] = lastState.distanceMm;
    }

    doc["gesture"] = lastGesture;
    doc["gesture_count"] = gestureCount;

    char payload[192];
    size_t length = serializeJson(doc, payload, sizeof(payload));

    mqtt.publish(stateTopic.c_str(), (const uint8_t *)payload, length, true);
}

static void onConnected() {
    Serial.println("mqtt: connected");

    mqtt.publish(availTopic.c_str(), ONLINE, true);

    // (Re)publish discovery on every connect so HA re-discovers after either side restarts.
    publishDiscovery();
    publishState();
}

static void reconnect() {
    if (millis() - lastAttemptMs < RECONNECT_EVERY_MS) {
        return;   // back off between attempts so we don't hammer the broker
    }

    lastAttemptMs = millis();

    // LWT: if this device drops, the broker publishes retained "offline" to the availability
    // topic, so HA marks it unavailable rather than showing a stale presence of ON.
    const char *user = strlen(MQTT_USER) ? MQTT_USER : nullptr;
    const char *pass = strlen(MQTT_USER) ? MQTT_PASS : nullptr;

    bool ok = mqtt.connect(nodeId.c_str(), user, pass, availTopic.c_str(), 1, true, OFFLINE);

    if (ok) {
        onConnected();
    } else {
        Serial.printf("mqtt: connect failed, state=%d; will retry\n", mqtt.state());
    }
}

void haBegin() {
    nodeId = "esp32c3_tofgest_" + macSuffix();
    stateTopic = nodeId + "/state";
    gestureTopic = nodeId + "/gesture";
    availTopic = nodeId + "/availability";

    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setBufferSize(1024);   // HA discovery payloads exceed PubSubClient's 256-byte default

    Serial.printf("mqtt: node id %s\n", nodeId.c_str());
}

void haLoop() {
    if (!netConnected()) {
        return;   // MQTT needs the Wi-Fi link first
    }

    if (!mqtt.connected()) {
        reconnect();
        return;
    }

    mqtt.loop();
}

bool haConnected() {
    return mqtt.connected();
}

void haPublishPresence(const PresenceState &state) {
    lastState = state;

    if (!mqtt.connected()) {
        return;   // the state goes out on reconnect
    }

    publishState();
}

void haPublishGesture(const char *gesture) {
    lastGesture = gesture;
    gestureCount++;

    if (!mqtt.connected()) {
        return;
    }

    // Unretained: a gesture is a moment, and a retained one would re-fire on every HA restart.
    mqtt.publish(gestureTopic.c_str(), gesture, false);

    publishState();
}
