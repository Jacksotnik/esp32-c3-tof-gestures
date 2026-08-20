#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#include "config.h"
#include "net.h"
#include "ha_mqtt.h"

// The node id comes from the chip MAC, so it is stable across reboots and unique per board. It is
// what the Pi addresses this unit by, and it prefixes every topic.
static const char *ONLINE = "online";
static const char *OFFLINE = "offline";

// Retained discovery configs this board used to publish, before Home Assistant became the Pi's
// business alone. An empty retained payload is how HA is told to forget an entity; without it the
// three would hang around greyed out for good and collide with the Pi's own.
static const char *RETIRED_DISCOVERY[] = {
    "homeassistant/binary_sensor/%s/presence/config",
    "homeassistant/sensor/%s/distance/config",
    "homeassistant/sensor/%s/gesture/config",
};

static WiFiClient wifiClient;
static PubSubClient mqtt(wifiClient);

static String nodeId;          // e.g. "esp32c3_tofgest_a1b2c3"
static String gestureTopic;    // "<nodeId>/gesture"
static String availTopic;      // "<nodeId>/availability"
static String frameTopic;      // "<nodeId>/frames"
static String frameRateTopic;  // "<nodeId>/frames/set"
static String sensorTopic;     // "<nodeId>/sensor"
static String sensorSetTopic;  // "<nodeId>/sensor/set"

// Filled by the MQTT callback, picked up by loop(). See haTakeSensorRequest().
static SensorRequest pendingRequest;
static bool requestPending = false;

// How many sensor frames to skip between published ones. Derived from the requested rate rather
// than timed, so the stream lands on real frames instead of drifting against them.
// What the sensor is actually running with. The sketch updates it once a request has been applied.
static SensorRequest currentSensor = {TOF_FREQUENCY_HZ, TOF_RANGING_CONTINUOUS,
                                      uint16_t(TOF_INTEGRATION_TIME_MS), TOF_MOTION_INDICATOR};

static bool motionActive = false;

static uint8_t framesPerPublish = 1;
static uint8_t framesSinceSent = 0;
static uint32_t frameCounter = 0;

static unsigned long lastAttemptMs = 0;
static const unsigned long RECONNECT_EVERY_MS = 5000;

static String macSuffix() {
    uint64_t mac = ESP.getEfuseMac();              // 48-bit, unique per chip
    uint32_t low = (uint32_t)(mac & 0xFFFFFF);     // low 24 bits -> 6 hex chars

    char buf[7];
    snprintf(buf, sizeof(buf), "%06x", low);

    return String(buf);
}

// A rate of 0 stops the stream. Anything else is rounded to a whole divisor of the sensor's frame
// rate, because that is all the sensor can actually deliver — asking for 10 out of 15 gets 7.5.
static void setFrameRate(uint8_t requestedHz) {
    if (requestedHz == 0) {
        framesPerPublish = 0;
        Serial.println("mqtt: frame stream stopped");
        return;
    }

    uint8_t divisor = (currentSensor.frequencyHz + requestedHz / 2) / requestedHz;

    framesPerPublish = divisor < 1 ? 1 : divisor;

    Serial.printf("mqtt: frame stream every %u sensor frames, about %.1f Hz\n",
                  framesPerPublish, float(currentSensor.frequencyHz) / float(framesPerPublish));
}

static void retireOldDiscovery() {
    for (uint8_t i = 0; i < sizeof(RETIRED_DISCOVERY) / sizeof(RETIRED_DISCOVERY[0]); i++) {
        char topic[128];
        snprintf(topic, sizeof(topic), RETIRED_DISCOVERY[i], nodeId.c_str());

        mqtt.publish(topic, (const uint8_t *)"", 0, true);
    }
}

// PubSubClient hands over the raw payload, which is not null-terminated.
static String payloadToString(const uint8_t *payload, unsigned int length) {
    String text;
    text.reserve(length);

    for (unsigned int i = 0; i < length; i++) {
        text += char(payload[i]);
    }

    text.trim();

    return text;
}

static void handleSensorRequest(const String &json) {
    JsonDocument doc;

    DeserializationError error = deserializeJson(doc, json);

    if (error) {
        Serial.printf("mqtt: sensor request is not JSON (%s)\n", error.c_str());
        return;
    }

    // Whatever the message leaves out keeps its current value, so a one-field message changes one
    // thing and nothing else.
    SensorRequest request = currentSensor;

    request.frequencyHz = doc["hz"] | request.frequencyHz;
    request.continuousRanging = doc["continuous"] | request.continuousRanging;
    request.integrationMs = doc["integration_ms"] | request.integrationMs;
    request.motionIndicator = doc["motion"] | request.motionIndicator;

    if (request.frequencyHz < 1 || request.frequencyHz > 15) {
        Serial.printf("mqtt: ignoring frequency %u; the part does 1..15 Hz at 8x8\n",
                      request.frequencyHz);
        return;
    }

    // A retained request is delivered again on every reconnect, and applying one costs a ranging
    // restart and a background relearn. Asking for what is already in force is a no-op.
    if (request.frequencyHz == currentSensor.frequencyHz &&
        request.continuousRanging == currentSensor.continuousRanging &&
        request.integrationMs == currentSensor.integrationMs &&
        request.motionIndicator == currentSensor.motionIndicator) {
        return;
    }

    pendingRequest = request;
    requestPending = true;

    Serial.printf("mqtt: sensor asked for %u Hz, %s\n", request.frequencyHz,
                  request.continuousRanging ? "continuous" : "autonomous");
}

static void onMessage(char *topic, uint8_t *payload, unsigned int length) {
    String text = payloadToString(payload, length);

    if (sensorSetTopic == topic) {
        handleSensorRequest(text);
        return;
    }

    if (frameRateTopic != topic) {
        return;
    }

    long requested = text.toInt();

    if (requested < 0 || requested > currentSensor.frequencyHz) {
        Serial.printf("mqtt: ignoring frame rate \"%s\"; 0..%u is the range\n",
                      text.c_str(), currentSensor.frequencyHz);
        return;
    }

    setFrameRate(uint8_t(requested));
}

static void onConnected() {
    Serial.println("mqtt: connected");

    mqtt.publish(availTopic.c_str(), ONLINE, true);
    mqtt.subscribe(frameRateTopic.c_str());
    mqtt.subscribe(sensorSetTopic.c_str());

    haPublishSensorConfig(currentSensor);
    retireOldDiscovery();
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
    gestureTopic = nodeId + "/gesture";
    availTopic = nodeId + "/availability";
    frameTopic = nodeId + "/frames";
    frameRateTopic = nodeId + "/frames/set";
    sensorTopic = nodeId + "/sensor";
    sensorSetTopic = nodeId + "/sensor/set";

    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(onMessage);

    mqtt.setBufferSize(1280);   // a frame is 778 bytes, well past PubSubClient's 256-byte default

    // publish() writes to the socket inline, so a broker that stops reading blocks this loop — and
    // this loop also drives the LED strip. The default 15 s would look exactly like the firmware
    // hanging; one second is still ugly but survivable, and frames are cheap to drop.
    mqtt.setSocketTimeout(1);

    setFrameRate(FRAME_STREAM_HZ);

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

void haPublishGesture(const char *gesture) {
    if (!mqtt.connected()) {
        return;   // a gesture is a moment; there is nothing sensible to send later
    }

    mqtt.publish(gestureTopic.c_str(), gesture, false);
}

void haSetMotionActive(bool active) {
    motionActive = active;
}

uint8_t haFrameRateHz() {
    if (framesPerPublish == 0) {
        return 0;
    }

    return currentSensor.frequencyHz / framesPerPublish;
}

void haPublishSensorConfig(const SensorRequest &config) {
    currentSensor = config;

    if (!mqtt.connected()) {
        return;   // it goes out on connect
    }

    JsonDocument doc;

    doc["hz"] = config.frequencyHz;
    doc["continuous"] = config.continuousRanging;
    doc["integration_ms"] = config.integrationMs;
    doc["motion"] = motionActive;
    doc["stream_hz"] = haFrameRateHz();
    doc["grid"] = TOF_GRID_SIZE;
    doc["firmware"] = FIRMWARE_VERSION;

    char payload[192];
    size_t length = serializeJson(doc, payload, sizeof(payload));

    mqtt.publish(sensorTopic.c_str(), (const uint8_t *)payload, length, true);
}

bool haTakeSensorRequest(SensorRequest &request) {
    if (!requestPending) {
        return false;
    }

    requestPending = false;
    request = pendingRequest;

    return true;
}

// Little-endian appenders. Both the C3 and the Pi are little-endian, so neither side swaps bytes.
static void appendU8(uint8_t *packet, uint16_t &offset, uint8_t value) {
    packet[offset++] = value;
}

static void appendU16(uint8_t *packet, uint16_t &offset, uint16_t value) {
    packet[offset++] = uint8_t(value);
    packet[offset++] = uint8_t(value >> 8);
}

// Signal, ambient and motion come out of the driver as 32-bit counts. Nothing this sensor reports
// in a room comes near 65535, and halving the packet is worth the saturation.
static uint16_t saturate(uint32_t value) {
    return value > 65535 ? 65535 : uint16_t(value);
}

void haPublishFrame(const VL53L5CX_ResultsData &data, uint8_t zoneCount) {
    if (framesPerPublish == 0 || !mqtt.connected()) {
        return;
    }

    framesSinceSent++;

    if (framesSinceSent < framesPerPublish) {
        return;
    }

    framesSinceSent = 0;
    frameCounter++;

    // Layout is documented in ha_mqtt.h.
    static uint8_t packet[16 + TOF_RESOLUTION * 11 + 64];

    uint16_t offset = 0;

    appendU8(packet, offset, 2);                 // format version
    appendU8(packet, offset, TOF_GRID_SIZE);
    appendU16(packet, offset, uint16_t(frameCounter));
    appendU16(packet, offset, uint16_t(frameCounter >> 16));
    appendU8(packet, offset, currentSensor.frequencyHz);

    uint8_t flags = 0;
    flags |= currentSensor.continuousRanging ? 0x01 : 0x00;
    flags |= motionActive ? 0x02 : 0x00;
    appendU8(packet, offset, flags);

    appendU16(packet, offset, currentSensor.integrationMs);

    for (uint8_t zone = 0; zone < zoneCount; zone++) {
        appendU16(packet, offset, uint16_t(data.distance_mm[zone]));
    }

    for (uint8_t zone = 0; zone < zoneCount; zone++) {
        appendU8(packet, offset, data.target_status[zone]);
    }

    for (uint8_t zone = 0; zone < zoneCount; zone++) {
        appendU16(packet, offset, saturate(data.signal_per_spad[zone]));
    }

    for (uint8_t zone = 0; zone < zoneCount; zone++) {
        appendU16(packet, offset, saturate(data.ambient_per_spad[zone]));
    }

    for (uint8_t zone = 0; zone < zoneCount; zone++) {
        appendU16(packet, offset, data.range_sigma_mm[zone]);
    }

    for (uint8_t zone = 0; zone < zoneCount; zone++) {
        appendU8(packet, offset, data.reflectance[zone]);
    }

    for (uint8_t zone = 0; zone < zoneCount; zone++) {
        appendU8(packet, offset, data.nb_target_detected[zone]);
    }

    for (uint8_t aggregate = 0; aggregate < 32; aggregate++) {
        appendU16(packet, offset, saturate(data.motion_indicator.motion[aggregate]));
    }

    mqtt.publish(frameTopic.c_str(), packet, offset, false);
}
