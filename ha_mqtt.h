#pragma once

#include <Arduino.h>

// MQTT client + Home Assistant MQTT Discovery. Publishes the node as one HA device with three
// entities: an occupancy binary sensor, the distance to whatever is in view, and the last gesture
// recognised. An availability (LWT) topic lets HA flag the device offline if it drops.
// Non-blocking — call haLoop() every loop() iteration.

struct PresenceState {
    bool present;
    int16_t distanceMm;   // -1 when the field of view is empty
};

void haBegin();
void haLoop();
bool haConnected();

void haPublishPresence(const PresenceState &state);

// Gestures are one-off events rather than a state, so each one also goes to its own topic
// unretained, which is what an HA automation can trigger on directly.
void haPublishGesture(const char *gesture);
