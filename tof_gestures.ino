// Gesture control with a VL53L5CX 8x8 ToF imager and a 4-pixel WS2812 strip on an ESP32-C3 SuperMini.
//
// Swipe left, right, up or down across the sensor, or push a hand toward it, and the strip answers:
// swipes run a light along the strip in the direction of travel, up and down flash green and orange,
// a push flashes white. With nothing happening the strip shows dim blue whenever something is in
// view, brightening as it comes closer.
//
// The same detection doubles as a presence sensor for Home Assistant: occupancy, the distance to
// whatever is in view, and the last gesture are published over MQTT with HA discovery. Gestures
// work with or without the network — Wi-Fi is brought up last and never gates the sensor.
//
// Wiring: SDA=GPIO5, SCL=GPIO6, LPn=GPIO7, INT=GPIO10, strip DIN=GPIO3.
// The hardware notes and the traps behind this setup are in ../tof_bringup/README.md.

#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

#include "config.h"
#include "gesture.h"
#include "led_effects.h"
#include "net.h"
#include "ha_mqtt.h"

static SparkFun_VL53L5CX tof;
static VL53L5CX_ResultsData tofData;      // ~1.5 KB, kept global rather than on the stack

// INT is a brief pulse rather than a level held until the data is read, so it has to be caught by
// an interrupt. The handler only raises a flag; the read itself happens in loop().
static volatile bool frameReady = false;

static bool backgroundReady = false;

#if DEBUG_TRACKS
static uint32_t lastTrackSequenceSeen = 0;
#endif

// --- Presence tracking ---
// Occupancy is deliberately slower than gesture detection: it holds for a while after the last
// sighting so HA sees a steady state rather than every flicker of the field of view.
static bool presenceReported = false;
static uint32_t lastSeenMs = 0;
static uint32_t lastPublishMs = 0;
static int16_t lastPublishedDistanceMm = -1;

static void IRAM_ATTR onTofInterrupt() {
    frameReady = true;
}

// The sensor keeps its own power across an MCU reset, so it is still ranging from the previous run
// when the sketch restarts — and loading firmware into a busy sensor fails. Cycling LPn puts its
// interface back to a known state.
static void resetSensorInterface() {
    // LPn low switches the sensor's I2C interface off; it needs to stay off long enough for the
    // part to settle before the interface is brought back and addressed again.
    digitalWrite(PIN_TOF_LPN, LOW);
    delay(100);

    digitalWrite(PIN_TOF_LPN, HIGH);
    delay(100);

    // Re-open the bus too: a transfer abandoned mid-way leaves the controller out of step with a
    // sensor that is still clocking out results from its previous session.
    Wire.end();
    delay(10);
    Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ_HZ);
    delay(10);
}

static void reportSensorError(SF_VL53L5CX_ERROR_TYPE errorCode, uint32_t errorValue) {
    Serial.printf("sensor error: code %u, value %lu\n", uint8_t(errorCode), errorValue);
}

static bool startSensor() {
    Serial.println("sensor: loading firmware over I2C (a couple of seconds)...");

    // A sensor left ranging by the previous sketch can need several rounds of this before it
    // accepts a fresh firmware load.
    bool started = false;

    for (uint8_t attempt = 1; attempt <= 5 && !started; attempt++) {
        started = tof.begin();

        if (!started) {
            Serial.printf("sensor: begin() failed on attempt %u, cycling LPn and retrying\n", attempt);
            resetSensorInterface();
        }
    }

    if (!started) {
        return false;
    }

    if (!tof.setResolution(TOF_RESOLUTION)) {
        Serial.println("sensor: setResolution failed");
        return false;
    }

    if (!tof.setRangingFrequency(TOF_FREQUENCY_HZ)) {
        Serial.println("sensor: setRangingFrequency failed");
        return false;
    }

    // After resolution and frequency, because what fits depends on both. More light per zone is
    // what gets presence out towards the sensor's rated range instead of thinning into invalid
    // zones — see the note in config.h.
    if (!tof.setIntegrationTime(TOF_INTEGRATION_TIME_MS)) {
        Serial.println("sensor: setIntegrationTime failed");
        return false;
    }

    if (!tof.startRanging()) {
        Serial.println("sensor: startRanging failed");
        return false;
    }

    return true;
}

static bool waitForFrame(uint32_t timeoutMs) {
    uint32_t startedAt = millis();

    while (millis() - startedAt < timeoutMs) {
        if (frameReady) {
            frameReady = false;

            return tof.getRangingData(&tofData);
        }

        delay(2);
    }

    return false;
}

// The empty scene has to be measured before anything can be judged as standing out from it.
static void learnBackground() {
    Serial.printf("learning the background over %u frames - keep the field of view clear\n",
                  BACKGROUND_FRAMES);

    uint8_t framesUsed = 0;

    while (framesUsed < BACKGROUND_FRAMES) {
        if (!waitForFrame(500)) {
            Serial.println("background: no frame from the sensor, retrying");
            continue;
        }

        framesUsed++;

        if (gestureLearnBackground(tofData)) {
            break;
        }
    }

    backgroundReady = true;

    Serial.println("background learned - gestures are live");
}

#if DEBUG_CALIBRATION
// What the sensor decided the empty scene looks like. A wall or a desk shows as a plausible
// distance; open space and anything the enclosure clips show as 0, meaning "no valid return".
static void dumpBackground() {
    const int16_t *background = gestureBackgroundGrid();

    Serial.println("background grid, mm per zone in raw sensor order (0 = no valid return):");

    for (uint8_t row = 0; row < TOF_GRID_SIZE; row++) {
        char line[96];
        int written = snprintf(line, sizeof(line), "bg row %u:", row);

        for (uint8_t column = 0; column < TOF_GRID_SIZE; column++) {
            uint8_t zone = row * TOF_GRID_SIZE + column;

            written += snprintf(line + written, sizeof(line) - written, " %5d", background[zone]);
        }

        Serial.println(line);
    }
}

// The sensor drops its frame rate silently when the integration time no longer fits the ranging
// period, and a gesture only lasts a handful of frames — so the rate is worth seeing, not assuming.
static void logFrameRate() {
    static uint32_t windowStartedMs = 0;
    static uint16_t framesInWindow = 0;

    framesInWindow++;

    uint32_t now = millis();

    if (now - windowStartedMs < 5000) {
        return;
    }

    Serial.printf("frames: %.1f fps\n", float(framesInWindow) * 1000.0f / float(now - windowStartedMs));

    windowStartedMs = now;
    framesInWindow = 0;
}

// One line per frame an object is in view. The raw column/row pair is the one to read while working
// out the orientation flags: it is what the sensor reports, before config.h reinterprets it.
static void logObject(const ObjectView &object) {
    if (!object.present) {
        return;
    }

    Serial.printf("object: col %.1f row %.1f -> x %.1f y %.1f  %d mm  %u zones\n",
                  object.rawColumn, object.rawRow, object.centerX, object.centerY,
                  object.distanceMm, object.zoneCount);
}
#endif

void setup() {
    Serial.begin(115200);

    // Native USB CDC blocks on write for up to 100 ms per call while a host holds the port open but
    // drains it slowly, which stalls the loop and looks exactly like the strip freezing. Zero means
    // drop output instead of waiting. See ../tof_bringup/README.md — this cost a whole session.
    Serial.setTxTimeoutMs(0);

    delay(2000);

    Serial.println();
    Serial.println("=== VL53L5CX gesture control " FIRMWARE_VERSION " ===");
    Serial.printf("cpu: %u MHz\n", getCpuFrequencyMhz());

    effectsBegin();
    effectsSelfTest();

    // LPn gates the sensor's I2C interface: low means it never answers.
    pinMode(PIN_TOF_LPN, OUTPUT);
    digitalWrite(PIN_TOF_LPN, HIGH);
    delay(10);

    pinMode(PIN_TOF_INT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_TOF_INT), onTofInterrupt, FALLING);

    Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ_HZ);

    tof.setErrorCallback(reportSensorError);

    if (!startSensor()) {
        effectsFailForever("sensor did not start - check SDA/SCL/LPn wiring and 3V3 supply");
    }

    Serial.printf("sensor: ranging at %ux%u, %u Hz\n", TOF_GRID_SIZE, TOF_GRID_SIZE, TOF_FREQUENCY_HZ);

    gestureReset();
    learnBackground();

#if DEBUG_CALIBRATION
    dumpBackground();
#endif

    // The network comes up last, on purpose: joining an AP blocks for a couple of seconds, and
    // gesture recognition should not wait on it — nor stop working if it never succeeds.
    netAddAP(WIFI_SSID_1, WIFI_PASS);
    netAddAP(WIFI_SSID_2, WIFI_PASS);
    netBegin();

    haBegin();
}

// Presence is derived from the same object the gestures use, but smoothed over time and published
// only when it actually changes — or periodically, so Home Assistant can tell the value is fresh.
static void updatePresence(const ObjectView &object) {
    uint32_t now = millis();

    if (object.present) {
        lastSeenMs = now;
    }

    bool presentNow = lastSeenMs != 0 && (now - lastSeenMs) < PRESENCE_HOLD_MS;

    int16_t distanceMm = object.present ? object.distanceMm : -1;

    bool presenceChanged = presentNow != presenceReported;

    bool distanceMoved = distanceMm >= 0 && lastPublishedDistanceMm >= 0 &&
                         abs(distanceMm - lastPublishedDistanceMm) >= DISTANCE_PUBLISH_DELTA_MM;

    bool distanceDue = distanceMoved && (now - lastPublishMs) >= DISTANCE_PUBLISH_MS;

    bool republishDue = (now - lastPublishMs) >= PRESENCE_REPUBLISH_MS;

    if (!presenceChanged && !distanceDue && !republishDue) {
        return;
    }

    presenceReported = presentNow;
    lastPublishedDistanceMm = distanceMm;
    lastPublishMs = now;

    if (presenceChanged) {
        Serial.printf("presence: %s\n", presentNow ? "detected" : "clear");
    }

    PresenceState state{presentNow, distanceMm};

    haPublishPresence(state);
}

void loop() {
    if (frameReady) {
        frameReady = false;

        if (tof.getRangingData(&tofData)) {
            Gesture gesture = gestureUpdate(tofData);

            ObjectView object = gestureCurrentObject();

            effectsSetIdle(object);
            updatePresence(gesturePresenceObject());

#if DEBUG_CALIBRATION
            logFrameRate();
            logObject(object);
#endif

#if DEBUG_TRACKS
            TrackSummary summary = gestureLastTrack();

            if (summary.sequence != lastTrackSequenceSeen && summary.durationMs >= GESTURE_MIN_DURATION_MS) {
                lastTrackSequenceSeen = summary.sequence;

                Serial.printf("track: dx %+.1f dy %+.1f closer %+d mm end %d mm %u zones %lu ms -> %s\n",
                              summary.travelX, summary.travelY, summary.approachMm,
                              summary.endDistanceMm, summary.zoneCount, summary.durationMs,
                              gestureName(summary.result));
            } else if (summary.sequence != lastTrackSequenceSeen) {
                lastTrackSequenceSeen = summary.sequence;
            }
#endif

            if (gesture != Gesture::NONE) {
                Serial.printf("gesture: %s\n", gestureName(gesture));

                effectsPlay(gesture);
                haPublishGesture(gestureName(gesture));
            }
        }
    }

    // Animations advance on their own clock, so they stay smooth between sensor frames.
    effectsUpdate();

    netLoop();
    haLoop();
}
