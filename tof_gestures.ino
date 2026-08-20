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
#include <vl53l5cx_plugin_motion_indicator.h>

#include "config.h"
#include "gesture.h"
#include "led_effects.h"
#include "net.h"
#include "ha_mqtt.h"

static SparkFun_VL53L5CX tof;
static VL53L5CX_ResultsData tofData;      // ~1.5 KB, kept global rather than on the stack

// The sensor's built-in motion detector. Not exposed by the SparkFun wrapper, so it is driven
// through the ST driver directly, which the wrapper leaves reachable as tof.Dev.
static VL53L5CX_Motion_Configuration motionConfig;

// What the sensor is set to right now. The Pi can change it over MQTT; see applySensorConfig().
static SensorRequest sensorConfig = {TOF_FREQUENCY_HZ, TOF_RANGING_CONTINUOUS,
                                     uint16_t(TOF_INTEGRATION_TIME_MS), TOF_MOTION_INDICATOR};

// A swipe lasts two or three frames at best once the sensor is slowed down for range, which is not
// enough to tell a gesture from a hand that merely appeared. Below the threshold the tracker is
// left alone entirely rather than allowed to guess.
static bool gesturesUsable = true;

// Whether the sensor is currently ranging. Stopping one that never started leaves the driver
// polling for an answer that will not come, which hangs the boot — so the first configuration
// must not try.
static bool sensorRanging = false;

// Whether the motion detector actually came up. Wanting it and having it are different things —
// the driver refuses a window it does not like — and the Pi needs to know which it got.
static bool motionActive = false;

// INT is a brief pulse rather than a level held until the data is read, so it has to be caught by
// an interrupt. The handler only raises a flag; the read itself happens in loop().
static volatile bool frameReady = false;

static bool backgroundReady = false;

#if DEBUG_TRACKS
static uint32_t lastTrackSequenceSeen = 0;
#endif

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

    return true;
}

// Everything that can be changed after the firmware is loaded. Ranging has to be stopped while any
// of it is written, so this also restarts it — and the caller relearns the background afterwards,
// since the scene is measured with whatever settings were in force at the time.
static bool applySensorConfig(const SensorRequest &config) {
    if (sensorRanging) {
        tof.stopRanging();
        sensorRanging = false;
        delay(10);
    }

    if (!tof.setResolution(TOF_RESOLUTION)) {
        Serial.println("sensor: setResolution failed");
        return false;
    }

    if (!tof.setRangingFrequency(config.frequencyHz)) {
        Serial.printf("sensor: setRangingFrequency(%u) failed\n", config.frequencyHz);
        return false;
    }

    // Integration time and continuous mode are alternatives, not a pair: in continuous mode the
    // laser is on for the whole frame, so the frame period is the exposure and the integration
    // setting is ignored. Which is why slowing the sensor down is what buys range.
    if (config.continuousRanging) {
        if (!tof.setRangingMode(SF_VL53L5CX_RANGING_MODE::CONTINUOUS)) {
            Serial.println("sensor: setRangingMode(CONTINUOUS) failed");
            return false;
        }
    } else {
        if (!tof.setRangingMode(SF_VL53L5CX_RANGING_MODE::AUTONOMOUS)) {
            Serial.println("sensor: setRangingMode(AUTONOMOUS) failed");
            return false;
        }

        if (!tof.setIntegrationTime(config.integrationMs)) {
            Serial.printf("sensor: setIntegrationTime(%u) failed\n", config.integrationMs);
            return false;
        }
    }

    motionActive = false;

    if (config.motionIndicator) {
        // These two go together. init() fills the config struct but, thanks to an inverted test in
        // the ST driver, only writes it to the part when it fails; set_distance_motion() is what
        // actually pushes the whole thing down. Calling init() alone configures nothing.
        uint8_t status = vl53l5cx_motion_indicator_init(tof.Dev, &motionConfig,
                                                        VL53L5CX_RESOLUTION_8X8);

        if (status == 0) {
            status = vl53l5cx_motion_indicator_set_distance_motion(tof.Dev, &motionConfig,
                                                                   TOF_MOTION_MIN_MM,
                                                                   TOF_MOTION_MAX_MM);
        }

        motionActive = status == 0;

        if (!motionActive) {
            Serial.printf("sensor: motion indicator refused (%u); ranging without it. The window "
                          "must be 400..4000 mm and no more than 1500 mm deep\n", status);
        }
    }

    haSetMotionActive(motionActive);

    if (!tof.startRanging()) {
        Serial.println("sensor: startRanging failed");
        return false;
    }

    sensorRanging = true;
    sensorConfig = config;
    gesturesUsable = config.frequencyHz >= GESTURE_MIN_FRAME_HZ;

    Serial.printf("sensor: %ux%u at %u Hz, %s, motion %s, gestures %s\n",
                  TOF_GRID_SIZE, TOF_GRID_SIZE, config.frequencyHz,
                  config.continuousRanging ? "continuous" : "autonomous",
                  motionActive ? "on" : "off",
                  gesturesUsable ? "on" : "off (frame rate too low)");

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

    if (!startSensor() || !applySensorConfig(sensorConfig)) {
        effectsFailForever("sensor did not start - check SDA/SCL/LPn wiring and 3V3 supply");
    }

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
    netBeginOta("tof-gestures");

    haBegin();
    haPublishSensorConfig(sensorConfig);
}

// The Pi can retune the sensor over MQTT. Applied here rather than in the MQTT callback: it stops
// ranging, talks I2C and relearns the scene, none of which belongs inside a network callback.
static void applyPendingSensorRequest() {
    SensorRequest request;

    if (!haTakeSensorRequest(request)) {
        return;
    }

    if (!applySensorConfig(request)) {
        Serial.println("sensor: the requested settings were refused; restoring what worked");
        applySensorConfig(sensorConfig);
    }

    // The background was measured with the old settings, and a different exposure gives different
    // readings — including in which zones there are readings at all.
    gestureReset();
    learnBackground();

    haPublishSensorConfig(sensorConfig);
}

void loop() {
    if (frameReady) {
        frameReady = false;

        if (tof.getRangingData(&tofData)) {
            // The whole grid goes to the Pi unfiltered, every field the sensor reports. Deciding
            // what any of it means is the Pi's job now.
            haPublishFrame(tofData, TOF_RESOLUTION);

            Gesture gesture = gesturesUsable ? gestureUpdate(tofData) : Gesture::NONE;

            effectsSetIdle(gesturesUsable ? gestureCurrentObject()
                                          : ObjectView{false, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0});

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

    applyPendingSensorRequest();
}
