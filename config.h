// Pin map and tuning constants for the gesture sketch.
// Wiring is identical to tof_bringup/ — see its README for the reasoning behind each choice.

#pragma once

#include <Arduino.h>

#include "secrets.h"   // Wi-Fi + MQTT credentials (git-ignored; copy from secrets.example.h)

#define FIRMWARE_VERSION "1.0.0"

// Set to 1 to log every completed track with the numbers behind the verdict. Off in normal use —
// this is what you turn on when thresholds need retuning after a remount.
#define DEBUG_TRACKS 0

static const uint8_t PIN_SDA = 5;
static const uint8_t PIN_SCL = 6;
static const uint8_t PIN_TOF_LPN = 7;
static const uint8_t PIN_TOF_INT = 10;
static const uint8_t PIN_LED_DATA = 3;

// SPI needs a clock pin; nothing is wired to this one, only MOSI reaches the strip.
static const uint8_t PIN_LED_CLOCK_UNUSED = 4;

static const uint16_t LED_COUNT = 4;
static const uint8_t LED_BRIGHTNESS = 64;

static const uint32_t I2C_FREQ_HZ = 400000UL;

static const uint8_t TOF_RESOLUTION = 64;
static const uint8_t TOF_GRID_SIZE = 8;
static const uint8_t TOF_FREQUENCY_HZ = 15;

// --- Detection ---

// A zone counts as occupied when it reads this much closer than the learned background. The gap is
// wide enough to ignore ranging noise (tens of mm) yet far below the distance a hand actually cuts.
static const int16_t OBJECT_MARGIN_MM = 250;

// Nothing further away than this is treated as a gesture, even if it stands out from the background.
// Gestures happen at arm's length; a person across the room must not steer the LEDs.
static const int16_t OBJECT_MAX_MM = 900;

// Presence reaches much further than gestures do — a person standing two metres away is still
// occupancy, just not a gesture. The sensor is good for 4 m, but readings get sparse at the far end
// in bright light, so this stops short of that. The background margin above still applies, so
// raising this does not by itself make the detector jumpy.
static const int16_t PRESENCE_MAX_MM = 3000;

// Below this many occupied zones the frame is treated as empty — single zones flicker on noise.
static const uint8_t MIN_OCCUPIED_ZONES = 3;

// --- Background learning ---

// Frames averaged at startup to learn the empty scene.
static const uint8_t BACKGROUND_FRAMES = 30;

// With no object in view the background creeps toward what is currently seen, so slow changes
// (someone moves the sensor, the scene shifts) do not permanently blind the detector.
static const float BACKGROUND_ADAPT_RATE = 0.02f;

// --- Gesture thresholds ---

// How far the centre of mass must travel across the grid to count as a swipe, in zones.
static const float SWIPE_MIN_TRAVEL_ZONES = 2.0f;

// A swipe has to complete within this window; slower motion is someone just holding a hand there.
static const uint32_t SWIPE_MAX_DURATION_MS = 1200;

// A track shorter than this is noise rather than an intended gesture.
static const uint32_t GESTURE_MIN_DURATION_MS = 80;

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
// someone moving about further away.
static const int16_t PUSH_MAX_END_MM = 500;

// --- Idle display ---

// Whether to hint that something is in view while no gesture is playing. Set false for a strip that
// stays dark until a gesture actually fires.
static const bool IDLE_SHOW_PRESENCE = true;

// Presence is shown on a single pixel, kept dim on purpose: lighting the whole strip every time a
// hand enters the field drowns out the animation that follows it.
static const uint8_t IDLE_MAX_LEVEL = 60;

// Presence brightness ramp: an object at IDLE_NEAR_MM shows brightest, at IDLE_FAR_MM dimmest.
static const int16_t IDLE_NEAR_MM = 80;
static const int16_t IDLE_FAR_MM = 700;

// --- Orientation ---

// Which way the grid is physically turned depends on how the module is mounted. Flip these after
// watching the position log: swipe left to right and see which coordinate rises.
static const bool GRID_SWAP_XY = false;
static const bool GRID_INVERT_X = false;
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
