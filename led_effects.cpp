#include "led_effects.h"
#include "config.h"

#include <Adafruit_NeoPixel.h>

static Adafruit_NeoPixel strip(LED_COUNT, PIN_LED_DATA, NEO_GRB + NEO_KHZ800);

static const uint32_t EFFECT_DURATION_MS = 450;

// WS2812 need no more than this; refreshing faster only burns cycles.
static const uint32_t REFRESH_INTERVAL_MS = 20;

static Gesture activeEffect = Gesture::NONE;
static uint32_t effectStartedMs = 0;

static ObjectView idleObject{false, 0.0f, 0.0f, 0, 0};

static uint32_t lastRefreshMs = 0;

void effectsBegin() {
    strip.begin();
    strip.setBrightness(LED_BRIGHTNESS);
    strip.clear();
    strip.show();
}

void effectsSelfTest() {
    const uint32_t colors[] = {
        strip.Color(255, 0, 0),
        strip.Color(0, 255, 0),
        strip.Color(0, 0, 255),
    };

    for (uint8_t c = 0; c < 3; c++) {
        strip.fill(colors[c]);
        strip.show();
        delay(250);
    }

    for (uint16_t i = 0; i < LED_COUNT; i++) {
        strip.clear();
        strip.setPixelColor(i, strip.Color(255, 160, 0));
        strip.show();
        delay(150);
    }

    strip.clear();
    strip.show();
}

void effectsPlay(Gesture gesture) {
    if (gesture == Gesture::NONE) {
        return;
    }

    activeEffect = gesture;
    effectStartedMs = millis();
}

void effectsSetIdle(const ObjectView &object) {
    idleObject = object;
}

// A single pixel running along the strip, brightest at its head and fading behind it.
static void drawRunner(float progress, bool towardsHigherIndex, uint32_t color) {
    float head = progress * float(LED_COUNT - 1);

    if (!towardsHigherIndex) {
        head = float(LED_COUNT - 1) - head;
    }

    for (uint16_t i = 0; i < LED_COUNT; i++) {
        float distance = fabsf(float(i) - head);
        float level = 1.0f - distance;

        if (level <= 0.0f) {
            strip.setPixelColor(i, 0);
            continue;
        }

        uint8_t r = uint8_t(((color >> 16) & 0xff) * level);
        uint8_t g = uint8_t(((color >> 8) & 0xff) * level);
        uint8_t b = uint8_t((color & 0xff) * level);

        strip.setPixelColor(i, strip.Color(r, g, b));
    }
}

// All pixels at once, fading out over the effect.
static void drawFlash(float progress, uint32_t color) {
    float level = 1.0f - progress;

    uint8_t r = uint8_t(((color >> 16) & 0xff) * level);
    uint8_t g = uint8_t(((color >> 8) & 0xff) * level);
    uint8_t b = uint8_t((color & 0xff) * level);

    strip.fill(strip.Color(r, g, b));
}

static void drawEffect(float progress) {
    switch (activeEffect) {
        case Gesture::SWIPE_RIGHT:
            drawRunner(progress, true, strip.Color(0, 180, 255));
            break;

        case Gesture::SWIPE_LEFT:
            drawRunner(progress, false, strip.Color(0, 180, 255));
            break;

        case Gesture::SWIPE_UP:
            drawFlash(progress, strip.Color(0, 255, 60));
            break;

        case Gesture::SWIPE_DOWN:
            drawFlash(progress, strip.Color(255, 120, 0));
            break;

        case Gesture::PUSH:
            drawFlash(progress, strip.Color(255, 255, 255));
            break;

        default:
            strip.clear();
            break;
    }
}

// Idle only hints that something is in view — one dim pixel that brightens as the object comes
// closer. Deliberately not the whole strip: a full-strip glow on every approach would upstage the
// gesture animation that follows it.
static void drawIdle() {
    strip.clear();

    if (!IDLE_SHOW_PRESENCE || !idleObject.present) {
        return;
    }

    int16_t clamped = constrain(idleObject.distanceMm, IDLE_NEAR_MM, IDLE_FAR_MM);
    float closeness = 1.0f - float(clamped - IDLE_NEAR_MM) / float(IDLE_FAR_MM - IDLE_NEAR_MM);

    uint8_t level = uint8_t(8.0f + closeness * float(IDLE_MAX_LEVEL - 8));

    strip.setPixelColor(0, strip.Color(0, level / 3, level));
}

void effectsUpdate() {
    uint32_t now = millis();

    if (now - lastRefreshMs < REFRESH_INTERVAL_MS) {
        return;
    }

    lastRefreshMs = now;

    if (activeEffect != Gesture::NONE) {
        uint32_t elapsed = now - effectStartedMs;

        if (elapsed < EFFECT_DURATION_MS) {
            drawEffect(float(elapsed) / float(EFFECT_DURATION_MS));
            strip.show();
            return;
        }

        activeEffect = Gesture::NONE;
    }

    drawIdle();
    strip.show();
}

void effectsFailForever(const char *reason) {
    Serial.printf("FATAL: %s\n", reason);

    while (true) {
        strip.fill(strip.Color(255, 0, 0));
        strip.show();
        delay(200);

        strip.clear();
        strip.show();
        delay(200);
    }
}
