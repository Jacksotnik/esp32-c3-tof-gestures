// Gesture recognition over the VL53L5CX 8x8 zone grid.
//
// The sensor sees a static scene (a ceiling, a wall, a desk) plus whatever moves in front of it.
// So the detector first learns that static scene as a per-zone background, then treats any zone
// reading clearly closer than its background as part of an object. The object's centre of mass is
// tracked from the moment it appears until it leaves, and the direction it travelled over that
// track is what makes a gesture.

#pragma once

#include <Arduino.h>
#include <SparkFun_VL53L5CX_Library.h>

enum class Gesture : uint8_t {
    NONE,
    SWIPE_LEFT,
    SWIPE_RIGHT,
    SWIPE_UP,
    SWIPE_DOWN,
    PUSH,
};

// What the detector currently sees. Exposed mainly so the sketch can log it while the mounting
// orientation is still being worked out.
struct ObjectView {
    bool present;
    float centerX;          // in zones, 0 .. 7, after the orientation flags are applied
    float centerY;
    float rawColumn;        // the same position before the flags — what the calibration log reads
    float rawRow;
    int16_t distanceMm;     // mean distance across the occupied zones
    uint8_t zoneCount;
};

// What a finished pass through the field of view amounted to. Published even when it produced no
// gesture — that is exactly the case worth explaining while thresholds are being tuned.
struct TrackSummary {
    uint32_t sequence;      // bumped once per completed track, so callers can spot a new one
    float travelX;          // in zones, signed
    float travelY;
    int16_t approachMm;     // positive means it came closer
    int16_t endDistanceMm;  // how close it was when the track ended
    uint8_t zoneCount;      // how much of the grid it covered — a hand and a torso differ here
    uint32_t durationMs;
    Gesture result;
};

const char *gestureName(Gesture gesture);

void gestureReset();

// Feed frames here until it returns true; the scene must be empty while it does.
bool gestureLearnBackground(const VL53L5CX_ResultsData &data);

// Returns a gesture on the frame where one completes, NONE otherwise.
Gesture gestureUpdate(const VL53L5CX_ResultsData &data);

// What the gesture tracker is working with: close range only.
ObjectView gestureCurrentObject();

// The same scene judged at presence range, which reaches much further. Occupancy comes from this
// one, so that someone standing across the room still counts.
ObjectView gesturePresenceObject();

TrackSummary gestureLastTrack();

// The learned background, TOF_RESOLUTION entries in raw zone order. A zero means the zone never
// returned a valid reading while learning, and is treated as open space rather than as a surface.
const int16_t *gestureBackgroundGrid();
