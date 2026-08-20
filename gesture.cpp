#include "gesture.h"
#include "config.h"

// Learned distance of the empty scene, per zone. Zones that never produced a valid reading during
// learning stay at zero, which means "open space" rather than "ignore this zone" — see
// isZoneOccupied().
static int16_t background[TOF_RESOLUTION];
static int32_t backgroundSum[TOF_RESOLUTION];
static uint16_t backgroundCounts[TOF_RESOLUTION];
static uint8_t backgroundFramesSeen = 0;

// Consecutive frames each zone has read like an object while the frame as a whole counted as empty.
// What decides whether a zone's background is allowed to drift — see adaptBackground().
static uint16_t occupiedFrames[TOF_RESOLUTION];

// The object currently in view, recomputed every frame — once at gesture range and once at the
// wider presence range.
static ObjectView currentObject;
static ObjectView presenceObject;

// One pass of an object through the field of view: from the frame it appears on to the frame it
// leaves. What happened in between is what gets classified.
struct Track {
    bool active;
    uint32_t startedAtMs;
    float startX;
    float startY;
    int16_t startDistanceMm;
    float lastX;
    float lastY;
    int16_t lastDistanceMm;

    // The moment the object was last actually seen. A track survives a few empty frames, and those
    // must not be counted as part of the gesture's duration.
    uint32_t lastSeenAtMs;

    // The most of the grid the object ever covered. A fingertip at the edge of the field and a hand
    // filling half the grid are the same track; the peak is what says which it was.
    uint8_t peakZoneCount;

    // Furthest the object has been during this track. A push is measured against this rather than
    // against the distance it happened to have when it entered the field: a hand that arrives
    // already close has no room left to travel 120 mm, yet it is still clearly a push.
    int16_t peakDistanceMm;
};

static Track track;

// Consecutive frames with nothing in the gesture view. The track only really ends once this reaches
// TRACK_GAP_FRAMES; see the comment there.
static uint8_t emptyFrames = 0;

// After a push fires, the hand is usually still in view. Without this the very next frame would
// start a fresh track and fire again; instead nothing new begins until the field clears.
static bool suppressUntilClear = false;

static TrackSummary lastTrack{0, 0.0f, 0.0f, 0, 0, 0, 0, Gesture::NONE};

const char *gestureName(Gesture gesture) {
    switch (gesture) {
        case Gesture::SWIPE_LEFT:  return "swipe left";
        case Gesture::SWIPE_RIGHT: return "swipe right";
        case Gesture::SWIPE_UP:    return "swipe up";
        case Gesture::SWIPE_DOWN:  return "swipe down";
        case Gesture::PUSH:        return "push";
        case Gesture::NONE:        return "none";
        default:                   return "unknown";
    }
}

void gestureReset() {
    memset(background, 0, sizeof(background));
    memset(backgroundSum, 0, sizeof(backgroundSum));
    memset(backgroundCounts, 0, sizeof(backgroundCounts));
    memset(occupiedFrames, 0, sizeof(occupiedFrames));

    backgroundFramesSeen = 0;

    currentObject = ObjectView{false, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0};
    presenceObject = ObjectView{false, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0};
    track = Track{false, 0, 0.0f, 0.0f, 0, 0.0f, 0.0f, 0, 0, 0, 0};
    emptyFrames = 0;
    suppressUntilClear = false;
}

// target_status 5 and 9 are the two states ST documents as a trustworthy range.
static bool isZoneValid(const VL53L5CX_ResultsData &data, uint8_t zone) {
    uint8_t status = data.target_status[zone];

    return status == 5 || status == 9;
}

bool gestureLearnBackground(const VL53L5CX_ResultsData &data) {
    for (uint8_t zone = 0; zone < TOF_RESOLUTION; zone++) {
        if (!isZoneValid(data, zone)) {
            continue;
        }

        backgroundSum[zone] += data.distance_mm[zone];
        backgroundCounts[zone]++;
    }

    backgroundFramesSeen++;

    if (backgroundFramesSeen < BACKGROUND_FRAMES) {
        return false;
    }

    for (uint8_t zone = 0; zone < TOF_RESOLUTION; zone++) {
        if (backgroundCounts[zone] == 0) {
            background[zone] = 0;   // never seen reliably; stays excluded from detection
            continue;
        }

        background[zone] = int16_t(backgroundSum[zone] / backgroundCounts[zone]);
    }

    return true;
}

// Grid coordinates depend on how the module is physically turned, so the raw row/column pair goes
// through the orientation flags from config.h before anything reads meaning into it.
static void mapZoneToXY(uint8_t zone, float &x, float &y) {
    float column = float(zone % TOF_GRID_SIZE);
    float row = float(zone / TOF_GRID_SIZE);

    if (GRID_SWAP_XY) {
        float swap = column;
        column = row;
        row = swap;
    }

    if (GRID_INVERT_X) {
        column = float(TOF_GRID_SIZE - 1) - column;
    }

    if (GRID_INVERT_Y) {
        row = float(TOF_GRID_SIZE - 1) - row;
    }

    x = column;
    y = row;
}

static bool isZoneOccupied(const VL53L5CX_ResultsData &data, uint8_t zone, int16_t maxDistanceMm) {
    if (!isZoneValid(data, zone)) {
        return false;
    }

    int16_t distance = data.distance_mm[zone];

    if (distance < OBJECT_MIN_MM || distance > maxDistanceMm) {
        return false;
    }

    // A zone with no learned background never returned anything while the scene was empty. That is
    // open space, or a corner the enclosure clips — either way there is no surface to stand out
    // from, so a valid reading in range is an object outright. Excluding these instead left a whole
    // blind column down one side of the grid once the sensor went into the box.
    if (background[zone] == 0) {
        return true;
    }

    return distance < background[zone] - OBJECT_MARGIN_MM;
}

static ObjectView measureObject(const VL53L5CX_ResultsData &data, int16_t maxDistanceMm) {
    ObjectView view{false, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0};

    float sumX = 0.0f;
    float sumY = 0.0f;
    float sumColumn = 0.0f;
    float sumRow = 0.0f;
    int32_t sumDistance = 0;

    for (uint8_t zone = 0; zone < TOF_RESOLUTION; zone++) {
        if (!isZoneOccupied(data, zone, maxDistanceMm)) {
            continue;
        }

        float x = 0.0f;
        float y = 0.0f;
        mapZoneToXY(zone, x, y);

        sumX += x;
        sumY += y;
        sumColumn += float(zone % TOF_GRID_SIZE);
        sumRow += float(zone / TOF_GRID_SIZE);
        sumDistance += data.distance_mm[zone];

        view.zoneCount++;
    }

    if (view.zoneCount < MIN_OCCUPIED_ZONES) {
        return ObjectView{false, 0.0f, 0.0f, 0.0f, 0.0f, 0, view.zoneCount};
    }

    view.present = true;
    view.centerX = sumX / float(view.zoneCount);
    view.centerY = sumY / float(view.zoneCount);
    view.rawColumn = sumColumn / float(view.zoneCount);
    view.rawRow = sumRow / float(view.zoneCount);
    view.distanceMm = int16_t(sumDistance / view.zoneCount);

    return view;
}

// With nothing in view the background drifts toward what is being seen now, so a scene that changes
// slowly (the sensor gets nudged, a chair is moved) does not blind the detector permanently.
//
// Except in zones that currently read like an object. This is called when the frame counts as
// empty, and that is a verdict over the whole grid: at range a person lights fewer zones than
// MIN_OCCUPIED_ZONES, so the frame reads empty while a couple of zones are looking right at him,
// and adapting those is how he gets written into the background of the only zones that could see
// him. Such a zone freezes until it has been stuck that way for BACKGROUND_RELEARN_FRAMES, which is
// long enough that it is the furniture that moved rather than a person standing still.
static void adaptBackground(const VL53L5CX_ResultsData &data) {
    for (uint8_t zone = 0; zone < TOF_RESOLUTION; zone++) {
        if (!isZoneValid(data, zone) || background[zone] == 0) {
            continue;
        }

        int16_t distance = data.distance_mm[zone];

        if (distance < background[zone] - OBJECT_MARGIN_MM) {
            if (occupiedFrames[zone] < BACKGROUND_RELEARN_FRAMES) {
                occupiedFrames[zone]++;

                continue;
            }
        } else {
            occupiedFrames[zone] = 0;
        }

        float drift = float(distance - background[zone]) * BACKGROUND_ADAPT_RATE;

        background[zone] += int16_t(drift);
    }
}

static Gesture classifyTrack() {
    // Measured to the last frame the object was actually seen, not to the frame the track was wound
    // up on: the empty frames a track is allowed to survive are not part of the gesture.
    uint32_t duration = track.lastSeenAtMs - track.startedAtMs;

    float travelX = track.lastX - track.startX;
    float travelY = track.lastY - track.startY;
    int16_t approachMm = track.startDistanceMm - track.lastDistanceMm;

    lastTrack.sequence++;
    lastTrack.travelX = travelX;
    lastTrack.travelY = travelY;
    lastTrack.approachMm = approachMm;
    lastTrack.endDistanceMm = track.lastDistanceMm;
    lastTrack.zoneCount = track.peakZoneCount;
    lastTrack.durationMs = duration;
    lastTrack.result = Gesture::NONE;

    if (duration < GESTURE_MIN_DURATION_MS || duration > SWIPE_MAX_DURATION_MS) {
        return Gesture::NONE;
    }

    // Sideways motion wins over vertical when both happened; a push only counts when the hand
    // stayed roughly in place and simply came closer.
    if (fabsf(travelX) >= SWIPE_MIN_TRAVEL_ZONES && fabsf(travelX) >= fabsf(travelY)) {
        lastTrack.result = travelX > 0.0f ? Gesture::SWIPE_RIGHT : Gesture::SWIPE_LEFT;
    } else if (fabsf(travelY) >= SWIPE_MIN_TRAVEL_ZONES) {
        lastTrack.result = travelY > 0.0f ? Gesture::SWIPE_DOWN : Gesture::SWIPE_UP;
    } else if (approachMm >= PUSH_MIN_APPROACH_MM &&
               approachMm >= int16_t(float(track.peakDistanceMm) * PUSH_MIN_APPROACH_RATIO) &&
               track.lastDistanceMm <= PUSH_MAX_END_MM) {
        lastTrack.result = Gesture::PUSH;
    }

    return lastTrack.result;
}

Gesture gestureUpdate(const VL53L5CX_ResultsData &data) {
    currentObject = measureObject(data, GESTURE_MAX_MM);
    presenceObject = measureObject(data, PRESENCE_MAX_MM);

    uint32_t now = millis();

    if (currentObject.present) {
        emptyFrames = 0;

        if (suppressUntilClear) {
            return Gesture::NONE;
        }

        if (!track.active) {
            track.active = true;
            track.startedAtMs = now;
            track.startX = currentObject.centerX;
            track.startY = currentObject.centerY;
            track.startDistanceMm = currentObject.distanceMm;
            track.peakDistanceMm = currentObject.distanceMm;
            track.peakZoneCount = 0;
        }

        if (currentObject.distanceMm > track.peakDistanceMm) {
            track.peakDistanceMm = currentObject.distanceMm;
        }

        if (currentObject.zoneCount > track.peakZoneCount) {
            track.peakZoneCount = currentObject.zoneCount;
        }

        track.lastX = currentObject.centerX;
        track.lastY = currentObject.centerY;
        track.lastDistanceMm = currentObject.distanceMm;
        track.lastSeenAtMs = now;

        // Something that has been in the field this long is not performing a gesture. Drop the
        // track instead of letting it run: a track only gets classified when it ends, so one that
        // never ends silently swallows every gesture made while it is open.
        if (now - track.startedAtMs > TRACK_MAX_DURATION_MS) {
            track.active = false;
            suppressUntilClear = true;

            lastTrack.sequence++;
            lastTrack.travelX = currentObject.centerX - track.startX;
            lastTrack.travelY = currentObject.centerY - track.startY;
            lastTrack.approachMm = track.startDistanceMm - currentObject.distanceMm;
            lastTrack.endDistanceMm = currentObject.distanceMm;
            lastTrack.zoneCount = track.peakZoneCount;
            lastTrack.durationMs = now - track.startedAtMs;
            lastTrack.result = Gesture::NONE;

            return Gesture::NONE;
        }

        // A push is judged while it happens rather than on the way out: the hand typically stays in
        // view and then withdraws, and by the time it leaves the approach has been undone again.
        // Swipes are still decided when the track ends, where the full travel is known.
        int16_t approachMm = track.peakDistanceMm - currentObject.distanceMm;
        float travelX = fabsf(currentObject.centerX - track.startX);
        float travelY = fabsf(currentObject.centerY - track.startY);

        bool stayedInPlace = travelX < SWIPE_MIN_TRAVEL_ZONES && travelY < SWIPE_MIN_TRAVEL_ZONES;

        // The distance jump on the frame a hand first appears is not a push — it is the object
        // simply coming into view. A push has to have been tracked for a moment first.
        bool trackedLongEnough = now - track.startedAtMs >= GESTURE_MIN_DURATION_MS;

        // Scale the bar with distance, so a push is as hard to trigger far away as it is up close,
        // and require it to finish within reach.
        int16_t ratioThreshold = int16_t(float(track.peakDistanceMm) * PUSH_MIN_APPROACH_RATIO);
        int16_t requiredApproachMm = max(PUSH_MIN_APPROACH_MM, ratioThreshold);

        bool endedWithinReach = currentObject.distanceMm <= PUSH_MAX_END_MM;

        if (approachMm >= requiredApproachMm && stayedInPlace && trackedLongEnough && endedWithinReach) {
            track.active = false;
            suppressUntilClear = true;

            lastTrack.sequence++;
            lastTrack.travelX = currentObject.centerX - track.startX;
            lastTrack.travelY = currentObject.centerY - track.startY;
            lastTrack.approachMm = approachMm;
            lastTrack.endDistanceMm = currentObject.distanceMm;
            lastTrack.zoneCount = track.peakZoneCount;
            lastTrack.durationMs = now - track.startedAtMs;
            lastTrack.result = Gesture::PUSH;

            return Gesture::PUSH;
        }

        return Gesture::NONE;
    }

    // Adapt against the presence view, not the gesture one: a person standing beyond arm's reach
    // is still there, and letting the background learn them away would erase them from occupancy.
    if (!presenceObject.present) {
        adaptBackground(data);
    }

    if (emptyFrames < 255) {
        emptyFrames++;
    }

    // One empty frame is not the end of a gesture — a hand crossing the field regularly drops below
    // the zone threshold for a frame, especially at the edges. Hold the track open a little.
    if (emptyFrames < TRACK_GAP_FRAMES) {
        return Gesture::NONE;
    }

    suppressUntilClear = false;

    if (!track.active) {
        return Gesture::NONE;
    }

    // The field has stayed clear: this is the frame the gesture is decided on.
    track.active = false;

    return classifyTrack();
}

ObjectView gestureCurrentObject() {
    return currentObject;
}

ObjectView gesturePresenceObject() {
    return presenceObject;
}

TrackSummary gestureLastTrack() {
    return lastTrack;
}

const int16_t *gestureBackgroundGrid() {
    return background;
}
