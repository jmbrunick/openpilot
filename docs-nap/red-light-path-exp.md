# Red light in our path (nap-dev experiment)

`redlightpathd`, param `NAPRedLightPathExp`, **default On** on nap-dev. Observe and log only.
It never brakes, steers, alerts, changes engagement, or touches longitudinal
or lateral control. Nothing in the car reads its message.

About once a second it looks for a lit red signal head in the part of the road
camera frame where the planned path (`modelV2.position`) leads, and logs one
`redLightPathNAP` message per tick.

## On by default

Settings → NAP → Driving Mannerisms → **Red light in path (experiment)** is On
by default on nap-dev (this is the testing branch). Changing only the key
default would leave a device that already stored `0` (the old default) Off.
A one-time manager migration (`NAPRedLightPathExpDefaultOnMigrated`) turns the
toggle On once at boot. After the marker is set, a later manual Off sticks.

The speed cap is unchanged: `NAPRedLightPathMaxMph` stays **70**.

To turn it off, use the same Settings toggle, or

```
HOST=10.21.60.183; ssh comma@$HOST 'cd /data/openpilot && python3 -c "from openpilot.common.params import Params; Params().put_bool(\"NAPRedLightPathExp\", False)"'
```

Takes effect on the next onroad start (the process only runs onroad).

## What it checks, in order

1. **Speed gate.** `NAPRedLightPathMaxMph` (default **70**, clamped 10 to 120).
   Above it the check does not run (`gate = skippedSpeed`). There is no federal
   (MUTCD) speed cap for signals and Minnesota has signalized 65 mph
   expressways, so the cap is a setting. Speed is `livePose`; a missing speed
   skips (`noData`). Stopped at a red light is checked.
2. **Map gate.** If the car's map data lists OSM `highway=traffic_signals`
   nodes, the camera is read only while one lies ahead along the heading
   within `max(150 m, 10 s of travel)` (`mapState = signalAhead`). With data
   and none ahead: `gate = skippedNoMapSignal`. With no signal data, or no
   signal within 5 km (the data may not cover here), `mapState = unknown` and
   the check keeps running under the speed gate.
3. **Camera.** One road-camera frame, the stoplightd lamp finder (red only) and
   its lamp sanity tests, on a crop of the frame around the path region.

Signal data is read only, from whichever of these exists: `overhead_us.sqlite`
or the map pack (`overhead` table, kind `signal`), a plain `traffic_signals(lat, lon)`
table, and the two files `signal_layer.py` maintains beside the pack:

* `signals_seed.sqlite`, written once per boot from `data/signals_seed.bin`
  (about 61,000 `highway=traffic_signals` nodes for MN, SD, ND, IA, WI, IL, IN
  and KY at about 10 m precision, 104 KB in git). Works offline, no setup.
* `signals_fetched.sqlite`, optional, for any other area:
  `python -m openpilot.selfdrive.redlightpathd.signal_layer fetch` (Overpass,
  100 mi around the last GPS fix by default; `status` shows what is on the car).

**Why this exists.** The nap-dev map pack has only `meta` and `ways` tables, and the
overhead layer that was meant to carry signals never reached nap-dev, so before
this every tick read `mapState = unknown` and the camera ran everywhere under the
speed cap. With signals loaded the camera runs only with a mapped signal ahead
(`skippedNoMapSignal` otherwise), and `unknown` now means the car is farther than
5 km from any known signal (rural stretches, or a state outside the seed).
A signal missing from OSM is not checked while the map has coverage; fetch fresh
data or report it if you see a miss.
Rebuild the seed with `python -m scripts.nap.build_signal_seed <state>.osm.pbf ...`.

## Point of no return (commit rule)

Once the car is within `COMMIT_S` = **3.5 s** of the mapped stop line (signal
distance / current speed) the light is no longer checked, so a green that turns
yellow or red this late is ignored and the car proceeds. Only a yellow or red
seen while more than 3.5 s out is reacted to. A stop already in progress (a lit
red was found farther out) keeps being checked normally until the line is passed.

* Why 3.5 s: a comfortable 3 m/s^2 stop needs `v / 6` seconds of travel (3.3 s at 45 mph,
  4.8 s at 65 mph); a yellow is about 3 to 4 s at 25 to 40 mph (ITE: 1 s reaction plus
  `v / (2a)`); the distance carries the 1.5 s GNSS lag and a 1 Hz tick. It is a constant
  (`gate.COMMIT_S`, kept in the 3 to 4 s range), not a setting.
* Below `COMMIT_MIN_MS` (4.5 m/s, about 10 mph) the rule does not apply: a stop takes a
  few metres, so a creeping queue or a car stopped at the line keeps checking.
* No map signal data (`unknown`) means no rule: the speed gate alone decides.
* The latch clears when the line is passed, the map loses the signal, or a farther
  signal becomes the nearest. The speed cap still wins over the commit rule.
* Log: `gate = noData`, `frameReason = committed`; `mapState` and `mapSignalM` stay filled.
  No new enum or capnp field.

## Path region and head pick

For each red lamp the camera ray is intersected with the plane `HEAD_HEIGHT_M`
(5.3 m) above the road under the path. That gives a distance ahead and a lateral
position. The lamp is in our path when its lateral position is within
`1.9 m + min(1.0, 0.012 * distance)` of the planned path at that distance. A
head over the next lane is about 3.5 m off the path and is excluded; so are
left and right turn lane heads. Among heads in the region the pick is the one
closest to the path centre (nearer wins a tie). Calibration comes from
`CalibrationParams`, the camera is the 3X road camera (1928x1208, f 2648).

Limits: a pole mounted head on the far corner (5 m or more off the path) is not
found; a very tall mast arm head can sit above the frame; a lamp on a car's
high brake light dead ahead can look like a head (the stoplightd lamp tests
cut most of these); the distance has about +/-20 percent from the head height
spread; `confidence` is a heuristic from lamp quality, path centring, size
agreement and persistence, not a probability.

## What is logged

Service `redLightPathNAP` (log.capnp `@114`, the reserved slot; no new
ordinal), 1 Hz, in the qlog and rlog:

| field | meaning |
|---|---|
| `gate` | `checked`, `skippedSpeed`, `skippedNoMapSignal`, `noData` |
| `speed`, `maxSpeed` | m/s used by the gate, and the cap |
| `mapState`, `mapSignalM`, `mapRangeM` | `unknown`/`signalAhead`/`none`, nearest mapped signal ahead (-1 none), range used |
| `redInPath` | a lit red head is in our path region this tick |
| `confidence` | 0..1 |
| `streak` | consecutive ticks with `redInPath` |
| `distM`, `pathM` | estimated distance to the head, and the path distance it matched at |
| `lateralM` | head lateral minus path lateral, + right |
| `pickX`, `pickY`, `pickSize` | full-res pixel and lens size of the picked head |
| `headsInPath`, `redTotal` | reds inside the region, reds that passed the lamp tests |
| `frameReason` | why `noData` (`no_frame`, `stale_frame`, `no_path`, `budget_pause`, ...) |
| `scanMs`, `reason` | detector time and a one line summary |

## HUD and ding

The experiment reuses the existing stoplight HUD chip and ding; it does not
add a new icon or wav.

* While moving, a `redInPath` flag shows the same **RED LIGHT** badge
  stoplightd uses when you are stopped at a red (rounded chip with a red
  dot, in the MAX column on the 3X and in the same status lines on mici).
  The flag holds 1.8 s after the last `redInPath` so a 1 Hz log does not
  flicker.
* The first time `redInPath` latches for a light (`streak == 1`, or after
  three clear ticks and the 10 s cooldown), soundd plays the same
  `light_green.wav` ding stoplightd uses when a red turns green. It plays
  once per detection, never while stoplightd is in its own stopped-at-red
  or green-flash state, and never when the experiment toggle is Off.
* Stoplightd wins when both are active: its stopped-at-red / GREEN - GO
  state is shown and sounded as before. There is no control effect.

View live over SSH (read only):

```
HOST=10.21.60.183; ssh comma@$HOST 'cd /data/openpilot && python3 selfdrive/debug/redlightpath_watch.py --hits'
```

Drop `--hits` to see every tick including the gate state. After a drive, load
the route with `tools/lib/logreader` and filter `redLightPathNAP`.

## Load

1 Hz, nice 19, cores 0 to 3, optional manager process (a crash cannot block
engage). Three conflated reads per tick (`modelV2`, `livePose`, GPS); no
`carState` and no `liveCalibration` socket (both are at the msgq reader cap;
`test_msgq_reader_budget` counts these three). The speed and map gates run
before the camera is touched. Three scans over 60 ms in a row pause the check
for 10 s.
