// Pin map and tuning constants for the gesture sketch.
// Wiring is identical to tof_bringup/ — see its README for the reasoning behind each choice.

#pragma once

#include <Arduino.h>

#include "secrets.h"   // Wi-Fi + MQTT credentials (git-ignored; copy from secrets.example.h)

#define FIRMWARE_VERSION "2.0.0"

// Set to 1 to log every completed track with the numbers behind the verdict. Off in normal use —
// this is what you turn on when thresholds need retuning after a remount.
#define DEBUG_TRACKS 0

// Set to 1 to dump the learned background grid at startup and print the object's position on every
// frame it is in view, in raw grid coordinates as well as mapped ones. This is what tells you which
// way the module is physically turned — see README, "Orientation". Noisy; off in normal use.
#define DEBUG_CALIBRATION 0

static const uint8_t PIN_SDA = 5;
static const uint8_t PIN_SCL = 6;
static const uint8_t PIN_TOF_LPN = 7;
static const uint8_t PIN_TOF_INT = 10;
static const uint8_t PIN_LED_DATA = 3;

// SPI needs a clock pin; nothing is wired to this one, only MOSI reaches the strip.
static const uint8_t PIN_LED_CLOCK_UNUSED = 4;

static const uint16_t LED_COUNT = 4;
static const uint8_t LED_BRIGHTNESS = 64;

// The strip's data-in end sits at the right-hand side of the enclosure, so pixel 0 is the rightmost
// LED. The effects all address pixels left to right; this maps that onto the strip's own order.
static const bool LED_REVERSE = true;

static const uint32_t I2C_FREQ_HZ = 400000UL;

static const uint8_t TOF_RESOLUTION = 64;
static const uint8_t TOF_GRID_SIZE = 8;

// The sensor is set up for the best data it can give, not for the fastest. In continuous mode the
// laser stays on for the whole frame, so the frame period *is* the exposure: at 5 Hz each zone
// collects light for 200 ms instead of the 66 ms that 15 Hz allows. That is what turns a marginal
// return at two and a half metres into a range instead of a "no target" — the same trick as on the
// other Pi project using this part.
//
// The cost is gestures: a swipe lasts 200-400 ms, which is one or two frames at 5 Hz, and a track
// cannot be judged from that. Recognition switches itself off below GESTURE_MIN_FRAME_HZ rather
// than publish nonsense. Both the rate and the mode can be changed at runtime over MQTT, so the
// trade can be made from the Pi without a cable — see ha_mqtt.h.
static const uint8_t TOF_FREQUENCY_HZ = 5;

// Below this frame rate gesture recognition is disabled: there are not enough frames in a swipe to
// tell one from a hand that simply appeared.
static const uint8_t GESTURE_MIN_FRAME_HZ = 10;

// How long each zone is allowed to collect light, in the sensor's default autonomous mode. Longer
// means more photons back from far-away, dark or oblique surfaces — which is to say, it is the
// knob that decides how much of the rated 4 m presence range is actually reachable rather than
// coming back as an invalid zone. The default is 5 ms.
//
// The ceiling is the frame period: an 8x8 frame is scanned as four sub-frames, so the cost is
// 4 x integration + ~4 ms overhead, and at 15 Hz there are only 66 ms to spend. 10 ms doubles the
// light per zone and still leaves a third of the budget spare; going much past that starts eating
// the frame rate, which the gesture tracker cannot afford — it only gets 3 to 8 frames per swipe
// as it is.
static const uint32_t TOF_INTEGRATION_TIME_MS = 10;

// Autonomous mode fires the laser only during the integration window; continuous keeps it on for
// the whole frame, which is the sensor's best ranging performance at the cost of current. Measured
// against autonomous at 10 ms, in the same spot: usable zones per frame 10.0 -> 11.7, furthest
// return 3064 -> 3207 mm. Integration time has no effect in continuous mode — the frame period
// takes its place, which is why lowering the frame rate is the real lever.
static const bool TOF_RANGING_CONTINUOUS = true;

// The sensor's own motion detector, which runs alongside ranging and reports movement aggregated
// onto a 4x4 map. It is computed inside the part from the raw histograms, so it sees things a
// frame-to-frame comparison of the reported distances cannot.
//
// The window it watches has hard limits in the driver: no nearer than 400 mm, no further than
// 4000 mm, and — the one that is easy to miss — no more than 1500 mm deep. Ask for more and the
// whole call is refused with 127. This covers arm's length out to about where the usable range
// ends in practice.
// Off by default: with it configured the part stopped raising the data-ready interrupt entirely
// and no frame ever arrived. Most likely it does not co-exist with continuous ranging, which ST's
// own example does not use. It can be switched on at runtime over MQTT to try that out without
// reflashing — which is the whole point of the settings being remote now.
static const bool TOF_MOTION_INDICATOR = false;
static const uint16_t TOF_MOTION_MIN_MM = 400;
static const uint16_t TOF_MOTION_MAX_MM = 1900;

// --- Raw frame streaming ---

// Presence is not decided here any more. The whole grid goes to the Raspberry Pi over MQTT and the
// Pi publishes occupancy to Home Assistant, because deciding "is somebody in the room" wants
// minutes of history and real compute, and because the answer can then be changed without a USB
// cable and a reflash. Gestures stay on this board: they are a closed loop with the LED strip at
// 15 Hz and a Wi-Fi round trip would ruin them.
//
// Ten frames a second is plenty for a walking person and costs ~2 KB/s on a broker Home Assistant
// shares. Publish at 0 to stop the stream; either can be set at runtime, see ha_mqtt.h.
static const uint8_t FRAME_STREAM_HZ = 10;

// --- Detection ---

// A zone counts as occupied when it reads this much closer than the learned background. The gap is
// wide enough to ignore ranging noise (tens of mm) yet far below the distance a hand actually cuts.
static const int16_t OBJECT_MARGIN_MM = 250;

// The gesture view is deliberately a shallow slab right in front of the device. It has to be: the
// unit sits facing whoever uses it, so their torso is permanently in the field a metre or so out,
// well inside the background margin. Zones beyond this are dropped before the centre of mass is
// computed, which is what keeps a hand at 250 mm from being averaged away by 30 zones of chest at
// 830 mm — measured, in the run that produced one 32-second track and not a single gesture.
// Set to roughly the length of an outstretched arm, which is as far out as a gesture is made. The
// margin to a seated torso is not huge: leaning right into the sensor can put a chest inside it.
static const int16_t GESTURE_MAX_MM = 500;

// Anything reading closer than this is the enclosure itself, not a hand — the sensor sits behind a
// cutout in the front panel and a clipped corner zone can return a few millimetres.
static const int16_t OBJECT_MIN_MM = 40;

// Presence reaches as far as the part does — a person standing three metres away is still
// occupancy, just not a gesture. This is the sensor's full rated range; the background margin above
// still applies, so raising it does not by itself make the detector jumpy.
//
// Worth knowing what actually limits presence in a given spot: it is not this number, it is
// whatever the sensor is looking at. A zone only reports presence for something OBJECT_MARGIN_MM
// nearer than its own background, so a wall 1.5 m away caps that zone at about 1.25 m no matter
// what is set here. The number bites only where the sightline is long — and in the zones that
// never saw anything at all while learning, which count as open space all the way out.
static const int16_t PRESENCE_MAX_MM = 4000;

// Below this many occupied zones the frame is treated as empty — single zones flicker on noise.
// Two is enough now that the gesture view is a 400 mm slab: nothing lives in there but a hand, so
// the threshold no longer has to defend against a noisy background, and a lower bar keeps the hand
// tracked for the extra frame or two at each edge of the field where only part of it is still in.
static const uint8_t MIN_OCCUPIED_ZONES = 2;

// --- Background learning ---

// Frames averaged at startup to learn the empty scene.
static const uint8_t BACKGROUND_FRAMES = 30;

// With no object in view the background creeps toward what is currently seen, so slow changes
// (someone moves the sensor, the scene shifts) do not permanently blind the detector.
static const float BACKGROUND_ADAPT_RATE = 0.02f;

// ...but a zone that currently reads like an object is held back, because "no object in view" is a
// verdict over the whole grid and a person at three metres lights only a zone or two — below
// MIN_OCCUPIED_ZONES, so the frame counts as empty while those very zones are staring straight at
// them. Left to adapt, their background reaches the person in about three seconds and he vanishes
// from exactly the zones that could see him. So an object-like zone freezes instead, and only
// starts adapting again once it has been stuck that way this long, at which point it is the scene
// that changed and not somebody standing in it. 900 frames is a minute at 15 Hz.
static const uint16_t BACKGROUND_RELEARN_FRAMES = 900;

// --- Gesture thresholds ---

// How far the centre of mass must travel across the grid to count as a swipe, in zones.
static const float SWIPE_MIN_TRAVEL_ZONES = 2.0f;

// A swipe has to complete within this window; slower motion is someone just holding a hand there.
static const uint32_t SWIPE_MAX_DURATION_MS = 1200;

// A track shorter than this is noise rather than an intended gesture.
static const uint32_t GESTURE_MIN_DURATION_MS = 80;

// How many consecutive empty frames end a track. One is too few: a hand crossing the field drops
// below the zone threshold for the odd frame, mostly at the edges where only a finger is still in
// view, and ending there chopped single swipes into two half-tracks — neither of which had
// travelled far enough to count for anything. Measured at 15 Hz, so each frame is ~66 ms.
static const uint8_t TRACK_GAP_FRAMES = 3;

// Past this the track is not a gesture at all — it is a hand parked in the field, or someone
// standing in it. It gets abandoned rather than left to swallow every gesture that follows, and
// nothing new starts until the field clears. Set above SWIPE_MAX_DURATION_MS so a slow-but-real
// gesture is still judged on its own merits first.
static const uint32_t TRACK_MAX_DURATION_MS = 2000;

// A push is a drop in distance, measured from the furthest point of the track, with little sideways
// travel. Deliberate pushes close 130–190 mm, against ~55 mm of incidental approach during a swipe.
static const int16_t PUSH_MIN_APPROACH_MM = 100;

// ...but a fixed millimetre threshold is not scale-free, and that made push far too eager at range:
// swipes are measured in zones, which are angular (a zone spans ~28 cm at two metres, so a swipe
// there needs half a metre of travel), while 100 mm of approach costs the same effort anywhere —
// a body shifting across the room clears it without trying. So the approach must also be a real
// fraction of where the movement started from.
static const float PUSH_MIN_APPROACH_RATIO = 0.25f;

// And a push has to end up within reach. It is a hand deliberately moved at the sensor, not
// someone moving about further away. Measured pushes into this enclosure ended at 144-220 mm.
static const int16_t PUSH_MAX_END_MM = 250;

// --- Idle display ---

// Whether to hint that something is in view while no gesture is playing. Set false for a strip that
// stays dark until a gesture actually fires.
static const bool IDLE_SHOW_PRESENCE = true;

// Presence is shown on a single pixel, kept dim on purpose: lighting the whole strip every time a
// hand enters the field drowns out the animation that follows it.
static const uint8_t IDLE_MAX_LEVEL = 60;

// Presence brightness ramp: an object at IDLE_NEAR_MM shows brightest, at IDLE_FAR_MM dimmest.
// The far end matches the gesture range, so the hint means "a gesture would register here".
static const int16_t IDLE_NEAR_MM = 80;
static const int16_t IDLE_FAR_MM = GESTURE_MAX_MM;

// --- Orientation ---

// Which way the grid is physically turned depends on how the module is mounted. Flip these after
// watching the position log: swipe left to right and see which coordinate rises.
//
// Measured for the enclosure, with the sensor facing whoever is using it: a hand moving to the
// right makes the raw column fall (-4.7 zones), so X is inverted. A hand moving up makes the raw
// row fall too (7.0 -> 0.3), which is already what the unflipped mapping wants, so Y is not.
// Neither axis is swapped: sideways swipes move the column and vertical ones move the row.
static const bool GRID_SWAP_XY = false;
static const bool GRID_INVERT_X = true;
static const bool GRID_INVERT_Y = false;

// --- Presence reporting to Home Assistant ---

// Presence stays on this long after the last sighting. Without the hold, a hand leaving the frame
// or a couple of zones flickering would flap the occupancy sensor in HA.
static const uint32_t PRESENCE_HOLD_MS = 10000;

// State is republished at least this often even when nothing changes, so HA never sits on a value
// it cannot tell is stale.
static const uint32_t PRESENCE_REPUBLISH_MS = 60000;

// Distance is rate-limited: it only goes out when it moved by this much and not more often than
// this. Presence changes and gestures always publish immediately.
static const uint32_t DISTANCE_PUBLISH_MS = 5000;
static const int16_t DISTANCE_PUBLISH_DELTA_MM = 100;
