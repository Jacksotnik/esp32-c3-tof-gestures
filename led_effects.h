// Visual feedback on the 4-pixel WS2812 strip.
//
// Two layers: a short animation played when a gesture is recognised, and an idle display that shows
// whether something is currently in view. Animations are driven from millis() rather than delays,
// so recognition keeps running at full frame rate while one plays.

#pragma once

#include <Arduino.h>
#include "gesture.h"

void effectsBegin();

// Walks the primaries so a dead pixel or a wrong colour order shows up before anything else runs.
void effectsSelfTest();

void effectsPlay(Gesture gesture);

// What to show when no animation is running.
void effectsSetIdle(const ObjectView &object);

// Call every loop; it decides on its own when to actually push data to the strip.
void effectsUpdate();

// Steady red blink, for a failure the user must see without a terminal. Never returns.
void effectsFailForever(const char *reason);
