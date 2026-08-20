# tof_gestures — hand gestures over a VL53L5CX, answered on a WS2812 strip

Swipe left, right, up or down across the sensor, or push a hand toward it. The strip answers:
swipes run a light along it in the direction of travel, up and down flash green and orange, a push
flashes white. Between gestures a single dim pixel shows that something is in view, brightening as
it comes closer.

## Home Assistant

The same detection doubles as a presence sensor. The node publishes over MQTT with HA discovery and
appears as one device, `ESP32-C3 ToF Gestures`, with three entities:

| Entity | Type | Notes |
|---|---|---|
| Presence | `binary_sensor`, `occupancy` | Reaches to `PRESENCE_MAX_MM` (4 m), the sensor's rated range. Holds for `PRESENCE_HOLD_MS` after the last sighting so it does not flap. |
| Distance | `sensor`, `distance` (mm) | Distance to whatever is in view; `unknown` when the field is empty, never a stale value. |
| Last gesture | `sensor` | The gesture name, with a `count` attribute so a repeat of the same gesture is still a change. |

Gestures also go to `<node_id>/gesture` unretained — that is the topic to trigger an HA automation
on. Unretained on purpose: a retained gesture would re-fire on every HA restart.

Availability uses an MQTT LWT, so if the node drops off, HA marks it unavailable instead of leaving
presence stuck at `ON`.

### Presence range is not gesture range

The two use separate distance caps, and the gap between them is what makes the thing work at all.
Gestures stop at `GESTURE_MAX_MM` (500 mm), about the length of an outstretched arm. Presence runs
to `PRESENCE_MAX_MM` (4 m), the sensor's full rated range, because a person standing three metres
away is still occupancy.

That gesture cap is not a nicety, it is load-bearing — see "Why the gesture view is a shallow slab".

Both still require a zone to read `OBJECT_MARGIN_MM` (250 mm) closer than its own learned
background, so widening the presence range does not by itself make the sensor jumpy. What it does
change is background adaptation: the background is only allowed to drift while the *presence* view
is empty. Adapting against the gesture view instead would quietly learn away anyone standing beyond
arm's reach, and occupancy would go off with the person still in the room.

What actually limits presence in a given spot is not that number, though — it is whatever the
sensor is pointed at. A zone only reports presence for something `OBJECT_MARGIN_MM` nearer than its
own background, so a wall 1.5 m away caps that zone at about 1.25 m however high the cap is set.
Point the unit down the long axis of a room, not at the nearest wall, and the 4 m is real; point it
at a bookcase and it is not. The exception is zones that never saw anything at all while learning:
those count as open space and reach all the way out.

Reaching the far end also needs light. In the sensor's default autonomous mode each zone integrates
for 5 ms, and distant, dark or oblique surfaces come back as invalid rather than as a range.
`TOF_INTEGRATION_TIME_MS` doubles that to 10 ms. The ceiling is the frame period — an 8x8 frame is
four sub-frames, so the cost is 4 x integration plus about 4 ms of overhead against the 66 ms that
15 Hz allows. Measured on this build, 10 ms leaves the frame rate at 15.2 fps.

The network is brought up *after* the sensor and background calibration, and nothing waits on it:
with no Wi-Fi the gestures and the strip work exactly the same, the node just publishes nothing.

### Credentials

`secrets.h` is git-ignored. Copy `secrets.example.h` over it and fill in the Wi-Fi and MQTT details —
or copy the one from `../meteo_ha/`, which targets the same broker.

## Hardware

- **Sensor:** VL53L5CX breakout, 8x8 zones, 63° FoV, up to 4 m, 15 Hz at 8x8. I2C address `0x29`.
- **Strip:** 4x WS2812B, 3-wire, fed from the board's `5V` pin.
- **Board:** ESP32-C3 SuperMini.
- **Enclosure:** a printed box carrying the sensor and, below it, the strip on the front panel. The
  unit stands on a desk facing whoever uses it, and that one fact is what the detector is tuned
  around — see "Why the gesture view is a shallow slab".

The strip's data-in end is at the right-hand side of the panel, so its pixel 0 is the *rightmost*
LED. Effects are written in enclosure coordinates, where position 0 is the leftmost LED, and
`LED_REVERSE` maps that onto the wiring — which is what makes a swipe to the right light up to the
right. Flip the flag if the strip is ever remounted the other way round. The boot self-test
deliberately sweeps in the strip's own order instead, starting at pixel 0, so it also shows which
end that is.

| Signal | GPIO | Notes |
|---|---|---|
| SDA | 5 | |
| SCL | 6 | |
| LPn | 7 | must be driven HIGH — the sensor's I2C is gated by it |
| INT | 10 | active-low, one brief pulse per frame |
| Strip DIN | 3 | 330 Ω in series at the strip end is good practice |
| Sensor VIN | 3V3 | on-board LDO, but 3.3 V keeps I2C levels matched |
| Strip +5V | 5V | USB VBUS through the board's Schottky, so really ~4.6 V |

The board exposes a single `GND` pad — sensor and strip grounds share it. USB gives 500 mA total:
~100 mA for the C3 (more with Wi-Fi), up to ~200 mA in the sensor's VCSEL peaks, so the sketch caps
strip brightness at 64/255.

### Three things that will bite you

Learned the hard way while bringing this hardware up:

1. **`Serial.setTxTimeoutMs(0)` is mandatory.** Native USB CDC blocks for up to 100 ms *per write*
   while a host holds the port open but drains it slowly. A sketch that prints steadily then spends
   more time blocked than running, and the symptom is not missing output — it is the LED strip
   freezing on its last frame. If a fault disappears exactly when you attach to the serial port,
   the serial port is the fault.
2. **INT is a pulse, not a level.** Polling the pin from the loop misses it almost every time and
   drops the frame rate below 1 fps. It has to be an interrupt.
3. **The sensor does not reset when the MCU does.** Its supply is never interrupted, so after a
   reflash it is still ranging from the previous session and refuses a fresh firmware load.
   `startSensor()` retries, cycling LPn and re-opening the bus in between.

## Building

This sketch needs a bigger app partition than the default: Wi-Fi, MQTT and the sensor's own 84 KB
firmware blob together fill 93% of the stock 1.2 MB partition. `huge_app` gives 3 MB and brings that
down to 38%. OTA is not used, so nothing is lost.

```bash
FQBN="esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=huge_app"
arduino-cli compile --fqbn "$FQBN" tof_gestures
arduino-cli upload  -p "$(ls /dev/cu.usbmodem* | head -1)" --fqbn "$FQBN" tof_gestures
```

## How recognition works

The sensor sees a static scene plus whatever moves in front of it, so detection is relative to that
scene rather than to any absolute distance.

1. **Learn the background.** The first 30 frames are averaged per zone with the field of view kept
   clear. A zone that never returns a valid reading gets no background, which means *open space*:
   anything valid that shows up there later, in range, is an object outright. It used to mean
   "ignore this zone", and that cost a whole blind column down one side of the grid once the sensor
   went into the enclosure and stopped having a scene in every direction.
2. **Find the object.** A zone counts as occupied when it reads `OBJECT_MARGIN_MM` closer than its
   own background, nearer than `GESTURE_MAX_MM`, and further than `OBJECT_MIN_MM` — the last one
   rejects the enclosure's own cutout. Fewer than `MIN_OCCUPIED_ZONES` occupied means an empty
   frame.
3. **Track it.** From the frame an object appears to the frame it leaves is one *track*. Its centre
   of mass and mean distance are updated every frame. Two guards keep a track honest: it survives
   up to `TRACK_GAP_FRAMES` empty frames before it counts as over, and it is abandoned outright
   after `TRACK_MAX_DURATION_MS`.
4. **Classify.** Sideways travel beats vertical travel when both happened. Swipes are judged when
   the track ends, where the whole travel is known. A push is judged *while it happens*, for two
   reasons found by measurement: a pushing hand stays in view and then withdraws, so by the time
   the track ends the approach has been undone (misses showed up in the log as long tracks with
   −270 to −480 mm of "approach"), and it is measured against the **furthest point of the track**
   rather than the entry distance — a hand that arrives already close has no room to travel the
   full threshold, yet is still plainly pushing.
5. **Drift with the scene.** With nothing in view the background creeps toward the current reading,
   so a sensor that gets nudged does not go permanently blind.

Measured in the enclosure, over a run of fifteen deliberate gestures — three of each — classified
fifteen for fifteen, with no spurious tracks in between:

| | travel | approach | duration |
|---|---|---|---|
| sideways swipe | 4.6–5.9 zones of 8 | −48 to +70 mm | 198–395 ms |
| vertical swipe | 5.0–7.0 zones of 8 | −77 to +77 mm | 263–527 ms |
| push | under 2.5 zones sideways | +171 to +241 mm | 131–198 ms |

Against thresholds of 2 zones and 100 mm, each gesture clears its own bar by more than double and
comes nowhere near the other's.

## Orientation

Which grid axis is "left to right" depends on how the module is mounted, so `config.h` carries
`GRID_SWAP_XY`, `GRID_INVERT_X` and `GRID_INVERT_Y`. For the enclosure mounting only
`GRID_INVERT_X` is set: a hand moving right makes the raw column fall, a hand moving up makes the
raw row fall — which is already what the unflipped mapping wants — and sideways motion stays on the
column, so nothing is swapped.

To recalibrate after remounting, set `DEBUG_CALIBRATION` to 1. Every frame with something in view
then prints the raw grid position next to the mapped one:

```
object: col 2.5 row 7.0 -> x 4.5 y 0.0  452 mm  2 zones
```

Swipe left to right: if `x` falls instead of rising, set `GRID_INVERT_X`. Swipe bottom to top: if
`y` rises instead of falling, set `GRID_INVERT_Y`. If a sideways swipe moves `y` instead of `x`,
set `GRID_SWAP_XY`.

Do the vertical pair exactly the way the device will actually be used, and be suspicious of the
result if two runs disagree. "Bottom to top" is ambiguous in a way "left to right" is not: a hand
sweeping up the face of the box and a hand arcing up over it are different movements, and the
sensor sees them differently. Two calibration runs here contradicted each other on Y for exactly
that reason, while agreeing perfectly on X.

One more trap, inherited from the previous mounting: if the sensor points at the ceiling, a hand
moving "up and down" in your frame of reference is moving *toward and away from* the sensor — that
is a push, not a vertical swipe, and no orientation flag will change it.

## Tuning

Everything adjustable is in `config.h`. The ones that matter in practice:

| Constant | Effect |
|---|---|
| `GESTURE_MAX_MM` | How deep the gesture slab is. The single most important number here — read the next section before raising it. |
| `OBJECT_MARGIN_MM` | How far below the background a zone must read to count. Lower catches more, at the price of noise. |
| `MIN_OCCUPIED_ZONES` | Raise it if stray reflections start tracks of their own. |
| `SWIPE_MIN_TRAVEL_ZONES` | How committed a swipe must be. |
| `SWIPE_MAX_DURATION_MS` | Slower than this is holding a hand there, not swiping. |
| `PUSH_MIN_APPROACH_MM` | Floor for how much closer a hand must come to count as a push. |
| `PUSH_MIN_APPROACH_RATIO` | The same requirement as a fraction of the starting distance — what keeps push from being trivially easy at range. |
| `PUSH_MAX_END_MM` | A push must finish within this distance. Raise it if you push from further out. |
| `TRACK_GAP_FRAMES` | How many empty frames a track survives. Lower it and fast swipes split in two; raise it and separate gestures merge. |
| `TRACK_MAX_DURATION_MS` | When to give up on a track and wait for the field to clear. |
| `TOF_INTEGRATION_TIME_MS` | Light collected per zone. Raises presence reach; too high and the frame rate quietly drops. |
| `LED_REVERSE` | Set when the strip's data-in end is on the right, so effects still run left to right. |
| `IDLE_SHOW_PRESENCE` | Set false for a strip that stays dark until a gesture fires. |

## Why the gesture view is a shallow slab

This was first brought up with the sensor pointing at the ceiling, where the only thing that ever
entered the frame was a hand. Putting it in a box on a desk, facing the person using it, broke
almost every gesture — and the reason is worth writing down, because nothing about it looks like a
gesture bug.

With a wall 1.4 m away as the background, a person sitting 830 mm from the sensor clears the 250 mm
margin easily, so 25 to 35 zones out of 64 read as "object" continuously. A track runs from the
frame an object appears to the frame it leaves, and swipes are classified when the track ends — so
the track never ended. One calibration run produced exactly **one track, 32.5 seconds long**, and
not a single gesture. The hand was perfectly visible in the raw data the whole time: the pushes are
there as clean 780 → 144 mm approaches. They just never got a verdict.

The centre of mass made it worse. It is averaged over every occupied zone, so a hand covering ten
zones at 250 mm was pulled back toward a chest covering twenty-five at 830 mm. Over the whole
32-second track the centre drifted 1.9 zones sideways, against a swipe threshold of 2.

`GESTURE_MAX_MM` fixes both at once, and it has to be applied per zone, *before* the centre of mass
is computed — not as a filter on the finished object. Zones beyond the cap simply do not exist as
far as gestures are concerned, so the torso is neither in the average nor in the track. Presence
still sees all of it, which is the point of keeping the two ranges apart.

Two smaller guards came out of the same session:

- `TRACK_MAX_DURATION_MS` abandons any track that overstays, so no single object can swallow
  gestures again even if it does get inside the cap.
- `TRACK_GAP_FRAMES` lets a track survive a few empty frames. A hand crossing the field drops below
  the zone threshold for the odd frame, mostly at the edges where only a finger is still in view,
  and ending the track there chopped single swipes into two half-tracks — neither of which had
  travelled far enough to count for anything. This one alone took a run from 12 gestures out of 15
  with five junk tracks in between, to 15 out of 15 with none.

The two detectors are independent by construction — two `measureObject()` calls over the same frame
with different caps — with one deliberate coupling: the background only adapts while the *presence*
view is empty. So while someone is in the room the background is frozen, which is the price of not
learning a standing person away.

## Why push has different rules from the swipes

Swipes are measured in **zones**, which are angular: a zone spans about 28 cm at two metres, so a
swipe out there needs half a metre of hand travel. Push started out measured in **millimetres**, and
that is not scale-free — the same 100 mm of approach costs no more effort across the room than it
does at arm's length. The result was a push that grew easier with distance exactly as swipes grew
harder, and any brisk movement of a whole body set it off.

Two rules fix it: the approach must be a real fraction of where the movement began
(`PUSH_MIN_APPROACH_RATIO`), and the push must end within reach (`PUSH_MAX_END_MM`). Measured after
the change — deliberate pushes closed 108–430 mm and ended 145–168 mm out, while movement further
away ended 829–854 mm out and was correctly rejected.

## Reading the log

Set `DEBUG_TRACKS` to 1 in `config.h` and every completed track is reported — including the ones
that produced nothing, which is exactly the case worth seeing while tuning, since the numbers name
the threshold that was missed:

```
track: dx +5.6 dy +1.6 closer  +70 mm end 415 mm  9 zones 263 ms -> swipe right
track: dx +1.0 dy -7.0 closer  -71 mm end 487 mm  8 zones 461 ms -> swipe up
track: dx -1.5 dy +1.6 closer +241 mm end 245 mm 26 zones 198 ms -> push
```

The zone count is the *most* of the grid the object ever covered during the track, not the count on
the frame it ended: a hand fills well over twenty zones at push range and a handful at the edge of
the field, and the peak is what tells those apart. The duration is measured to the last frame the
object was actually seen, so the empty frames a track is allowed to survive are not counted in.

`DEBUG_CALIBRATION` is the noisier one. It dumps the learned background grid at startup, prints the
frame rate every five seconds, and prints a line per frame while anything is in view. The
background dump is worth a look on its own — it is what tells you the enclosure is clipping a
corner, or that there is no scene close enough to give the zones any background at all:

```
bg row 0:     0  1399  1426  1416  1446  1578  1594  1615
```

That leading zero is a zone that never returned a valid reading. One or two are normal. A whole
column of them, as here, is the field of view running past the edge of whatever the unit is
pointed at.

Single-frame blips are filtered out; they are never gestures and only bury the rest. Leave both
flags at 0 in normal use — turn them on after remounting the sensor, when thresholds need
revisiting.
