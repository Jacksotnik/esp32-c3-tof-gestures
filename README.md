# tof_gestures — a VL53L5CX zone grid on the wire, and gestures on the board

Two jobs, split by whether the answer needs history.

**On the board.** The sensor runs at its best-data settings and the whole 8x8 grid — every field it
reports, not just the range — is published to MQTT for the Raspberry Pi to interpret. The board
judges nothing about the room.

**Also on the board, because it has to be.** Gesture recognition: swipe left, right, up or down
across the sensor, or push a hand toward it, and a 4-pixel strip answers within the same frame the
hand is seen in. That loop cannot go over Wi-Fi, so it stays local — and it switches itself off when
the sensor is slowed down for range, since a swipe crossing the field in two frames is not something
worth guessing at.

**On the Pi.** Presence, occupancy, and everything Home Assistant sees. Deciding whether somebody is
in a room wants minutes of history and real memory; a microcontroller has neither, and getting that
wrong on-device is what this rewrite came out of. The story is in "How presence ended up on the Pi".

## Topics

Everything is under a node id derived from the chip MAC, stable across reboots:

| Topic | Direction | What |
|---|---|---|
| `<node>/frames` | out | one packed frame, binary, 778 bytes for an 8x8 grid |
| `<node>/gesture` | out | the gesture name the moment it is recognised, unretained |
| `<node>/availability` | out | `online`, with `offline` as the MQTT Last Will |
| `<node>/sensor` | out | the settings in force, retained JSON |
| `<node>/sensor/set` | in | JSON to change them, e.g. `{"hz": 5, "continuous": true}` |
| `<node>/frames/set` | in | frames per second to publish; `0` stops the stream |

Publish the two `set` topics **retained** and the node picks them up on connect, so a chosen rate or
sensor profile survives a reboot of the board. Asking for settings that are already in force is a
no-op, so a retained request does not cost a ranging restart on every reconnect.

The board publishes no Home Assistant discovery of its own. It used to, and the retained configs are
actively cleared on connect so the entities do not linger greyed out beside the Pi's.

`sensor/set` is the important one: frame rate, ranging mode, integration time and the motion detector
can all be changed from the Pi, live, without a cable. Reconfiguring stops ranging, applies the
change, restarts, and relearns the gesture background — a couple of seconds of no frames.

### What it costs the broker

Worth knowing before leaving it running on a broker Home Assistant shares, and worth knowing that
slowing the sensor down did *not* reduce it — the packet grew four times over while the rate fell
by three:

| | frames to MQTT | packet | traffic | per day |
|---|---|---|---|---|
| distance and status only, 7.5 Hz | 7.5/s | 198 B | 1.5 KB/s | 128 MB |
| every field, 5 Hz | 5/s | 778 B | 3.9 KB/s | 336 MB |
| every field, published every third frame | 1.7/s | 778 B | 1.3 KB/s | **112 MB** |

The two rates are independent, which is the point: exposure comes from the *sensor's* frame period,
so the stream can be thinned without costing any data quality at all. Run the sensor at 5 Hz and
publish at 2 (`frames/set`) for everyday use; turn the stream up when recording for analysis.

### What a frame carries

Per zone, in raw sensor order: `distance_mm`, `target_status`, `signal_kcps`, `ambient_kcps`,
`range_sigma_mm`, `reflectance`, `nb_target`. Then the sensor's 32-entry motion map. The exact byte
layout is documented at the top of `ha_mqtt.h`.

Two of those matter more than they look. `signal` against `ambient` is the actual signal-to-noise of
that zone — a zone reading 5 kcps of return against 20 kcps of daylight is guessing, whatever its
status says. And `range_sigma_mm` is the sensor's own error bar: 4-8 mm where the return is strong,
23-40 mm where it is marginal. Neither was available to the on-board logic, and both are exactly
what a decision about a far-away, poorly-lit person should be weighted by.

Distances in zones the sensor rejected are **stale buffer content, not measurements** — checked
directly: across 170 frames every permanently-rejected zone sat frozen on a single value, spread
zero. There is no hidden signal to recover there.

## Getting the most out of the grid

The settings that buy range and the settings that buy frame rate are the same settings pulling in
opposite directions, and this build is tuned for the former:

- **Continuous ranging.** The laser is on for the whole frame instead of only during an integration
  window. Measured against autonomous at 10 ms, same spot: usable zones per frame 10.0 -> 11.7.
- **5 Hz, not 15.** In continuous mode the frame period *is* the exposure, so a slower frame is a
  longer one — 200 ms of light per zone instead of 66. Measured, same spot: usable readings
  64.3% -> **78.5%**, usable zones per frame 41 -> **50 of 64**.

Both are live-adjustable from the Pi, so the trade can be made from the other end of the house.

### What actually limits the range

Not the algorithm, and not the 4 m on the datasheet — that figure is a white 88%-reflective target
in darkness. A person in dark clothing in a lit room is a far worse target, and about 2.5 m is what
this part delivers.

Two things make it much worse, both learned the hard way:

- **Do not point it at a window.** Daylight is a powerful 940 nm source, which is exactly where this
  sensor listens, and glass returns the pulse specularly or not at all. Same board, same settings,
  aimed at a window versus an interior wall: usable readings **15.5% versus 64.3%**. It also means
  the thing behaves differently at noon and at midnight, which reads as random flakiness.

  This one is *measurable*, and that is what `ambient_kcps` is for. Aimed at a window with the wall
  beside it, the ambient map shows the window corner at 159-322 kcps/SPAD against 16-60 everywhere
  else, and zone reliability collapses in lockstep:

  | ambient per SPAD | zones | mean reliability |
  |---|---|---|
  | under 40 kcps | 37 | 41.5% |
  | 40-80 | 17 | 19.4% |
  | 80-160 | 6 | **0%** |
  | over 160 | 4 | **0%** |

  Above roughly 80 kcps/SPAD a zone returns nothing at all, without exception. Since ambient is
  measured every frame and the sun moves, whatever consumes these frames can mask blinded zones as
  they blind — rather than behaving differently twice a day for no visible reason.
- **Whatever it faces is a wall it cannot see past.** Detection is relative to a learned background,
  so a sofa at 1.65 m caps those zones at about 1.4 m. Measured: presence first triggered at
  1395 mm and never beyond, in a room where the person was walking at 2 to 4 m.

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
   `startSensor()` retries, cycling LPn and re-opening the bus in between. If firmware hangs
   mid-transaction, cycling LPn is *not* enough to recover — the USB has to come out.
4. **Never call `stopRanging()` before ranging has started.** The driver polls for an acknowledgement
   that never arrives and the boot hangs silently, before any log line that would explain it.
   `applySensorConfig()` tracks whether the sensor is running for exactly this reason.
5. **The motion indicator has two traps of its own.** Its window must be 400-4000 mm and no deeper
   than 1500 mm, or the call is refused with a bare `127`. And
   `vl53l5cx_motion_indicator_set_resolution()` writes its config to the part only *when it fails* —
   an inverted test in ST's own code — so `init()` on its own configures nothing;
   `set_distance_motion()` is what actually pushes it down. With it genuinely configured this build
   stopped receiving the data-ready interrupt altogether, most likely because continuous ranging and
   the motion detector do not co-exist (ST's example uses autonomous). It ships off, switchable at
   runtime for anyone who wants to chase it.

## Building and updating

The sketch needs a bigger app partition than the stock 1.2 MB, which Wi-Fi, MQTT and the sensor's
own 84 KB firmware blob together fill to 93%. `min_spiffs` gives two 1.9 MB app partitions — the
build sits at 65% of one — and the second is what makes over-the-air updates possible. That matters
more than the headroom `huge_app` would give instead: this thing lives in another room.

```bash
FQBN="esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=min_spiffs"
arduino-cli compile --fqbn "$FQBN" tof_gestures
arduino-cli upload  -p "$(ls /dev/cu.usbmodem* | head -1)" --fqbn "$FQBN" tof_gestures
```

### Over the air

Once a build with OTA in it is on the board, the cable is done. Everything else about this node is
already remote — sensor settings, frame rate, all of the presence logic on the Pi — and firmware was
the last thing that was not.

```bash
SCRATCH=$(mktemp -d)
arduino-cli compile --fqbn "$FQBN" --output-dir "$SCRATCH" tof_gestures
ESPOTA=$(ls ~/Library/Arduino15/packages/esp32/hardware/esp32/*/tools/espota.py | head -1)
python3 "$ESPOTA" -i <node-ip> -p 3232 -f "$SCRATCH/tof_gestures.ino.bin"
```

The node also announces itself over mDNS as `tof-gestures`. An update takes over the loop
completely, so the strip and the sensor stop for its duration and the board reboots at the end.

Define `OTA_PASSWORD` in `secrets.h` to require one. Without it any host on the LAN can push
firmware to the node.

**The cable is still the only way back** from a firmware that does not reach Wi-Fi, or from a sensor
wedged mid-transaction — see the trap list above. Keep the enclosure openable.

## How gesture recognition works

None of this runs below `GESTURE_MIN_FRAME_HZ`, and the shipped profile is under it: at 5 Hz a swipe
crosses the field in one or two frames, which is not enough to tell it from a hand that appeared and
left. Raise the sensor rate over MQTT to bring it back.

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
| `TOF_FREQUENCY_HZ` | Frame rate, and in continuous mode the exposure with it. Lower is more range and fewer gestures. |
| `TOF_RANGING_CONTINUOUS` | Laser on for the whole frame. More light, more current, integration time ignored. |
| `GESTURE_MIN_FRAME_HZ` | Below this the tracker is switched off rather than allowed to guess. |
| `FRAME_STREAM_HZ` | How much of the sensor's output reaches MQTT. Rounded to a whole divisor of the frame rate. |
| `IDLE_SHOW_PRESENCE` | Set false for a strip that stays dark until a gesture fires. |

## How presence ended up on the Pi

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

`GESTURE_MAX_MM` fixes that for gestures, and it has to be applied per zone, *before* the centre of
mass is computed — not as a filter on the finished object. Zones beyond the cap simply do not exist
as far as gestures are concerned, so the torso is neither in the average nor in the track.

Presence was a different matter, and the shallow slab is no answer for it. Two more rounds of
measurement said why: the range that occupancy needs is capped by whatever furniture the sensor
faces, and by daylight, and by the reflectance of clothing — none of which a threshold fixes. Worse,
the background adaptation was quietly making it harder. It ran whenever the *frame* counted as
empty, which at range is most of the time, since a person three metres away lights fewer zones than
the threshold; so it adapted the very zones that could see them, and wrote them into the background
in about three seconds. That is fixed here too, but the deeper problem stands: this decision wants
a long memory and a view of signal-to-noise, and neither fits on the board. It is the Pi's now.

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
