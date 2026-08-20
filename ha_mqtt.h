#pragma once

#include <Arduino.h>
#include <SparkFun_VL53L5CX_Library.h>

// The board's MQTT link. It publishes nothing Home Assistant reads directly: the Raspberry Pi owns
// every entity, and this side only feeds it. Three topics, all under the node id, which is derived
// from the chip MAC so it survives reboots:
//
//   <nodeId>/frames        the raw zone grid, binary, at the current rate (see below)
//   <nodeId>/gesture       the name of a gesture the moment it is recognised, unretained
//   <nodeId>/availability  "online", with "offline" as the MQTT Last Will
//
// Gesture recognition stays on this board because it has to: the strip answers within the same
// 15 Hz frame the hand is seen in, and a Wi-Fi round trip does not fit in that. What went to the
// Pi is every decision that wants history and compute rather than immediacy — presence above all.
// So the board reports the gesture as a bare event and the Pi decides what Home Assistant sees.
//
// Non-blocking — call haLoop() every loop() iteration.

void haBegin();
void haLoop();
bool haConnected();

// Published unretained: a gesture is a moment, and a retained one would re-fire on every restart
// of whatever is listening.
void haPublishGesture(const char *gesture);

// --- Raw frame streaming ---
// Everything the sensor reports about every zone goes to the Raspberry Pi, unfiltered. The board
// makes no judgement about which readings are worth keeping: that is exactly the decision that got
// made badly on hardware too small to hold any history, and it is the Pi's now.
//
//   <nodeId>/frames        one packed frame, unretained
//   <nodeId>/frames/set    frames per second to publish; 0 stops the stream
//   <nodeId>/sensor        the sensor settings currently in force, retained JSON
//   <nodeId>/sensor/set    JSON to change them, e.g. {"hz": 5, "continuous": true}
//
// Packed rather than JSON, because JSON of this much per-zone data runs to several kilobytes a
// frame. Layout, all little-endian, 778 bytes for an 8x8 grid:
//
//   0        uint8    format version, currently 2
//   1        uint8    grid size, 8
//   2..5     uint32   frame counter since boot, so the Pi can see what it missed
//   6        uint8    ranging frequency in Hz currently in force
//   7        uint8    bit 0 set for continuous ranging, bit 1 set if motion data is present
//   8..9     uint16   integration time in ms, meaningful only in autonomous mode
//   then, one array after another, 64 entries each in raw sensor order:
//     int16    distance_mm       what the zone ranged
//     uint8    target_status     ST's validity code; 5, 9 and 10 are real ranges
//     uint16   signal_kcps       return strength per SPAD, saturating at 65535
//     uint16   ambient_kcps      background light per SPAD — daylight shows up here
//     uint16   range_sigma_mm    the sensor's own uncertainty on that range
//     uint8    reflectance       estimated target reflectance, percent
//     uint8    nb_target         targets the zone resolved
//   then 32 entries:
//     uint16   motion            the sensor's motion map, 4x4 aggregates, saturating
//
// Distances in zones the sensor rejected are stale buffer content, not measurements — checked, and
// they sit frozen on one value for as long as the zone stays rejected. Signal and ambient are the
// fields worth judging a rejected zone by.

void haPublishFrame(const VL53L5CX_ResultsData &data, uint8_t zoneCount);

// Whether the sensor's motion detector is actually running. It sets the motion bit in the frame
// flags, so the Pi can tell a genuine zero from a detector that never came up.
void haSetMotionActive(bool active);

// What the Pi last asked the sensor to be set to. Returns false when nothing new has been asked.
// Polled from loop() rather than applied in the MQTT callback: reconfiguring means stopping the
// sensor, talking I2C and relearning the background, none of which belongs inside a network
// callback.
struct SensorRequest {
    uint8_t frequencyHz;
    bool continuousRanging;
    uint16_t integrationMs;
    bool motionIndicator;
};

bool haTakeSensorRequest(SensorRequest &request);

// Publishes what the sensor is actually running with, retained, so the Pi knows what it is reading.
void haPublishSensorConfig(const SensorRequest &config);
