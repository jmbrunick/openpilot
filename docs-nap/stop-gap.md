# Stop Gap (`NAPStopGap`, default On)

## What it does

When the car in front is coming to a **full stop**, openpilot no longer stops
at your moving follow distance (City follow 7 used to leave 16–28 m). It eases
in and settles about **10 ft (3.0 m)** behind the stopped car, the way a
person pulls up at a light.

* Trigger: the lead itself is stopping (standing, or braking hard enough to
  stop within a few seconds). A stop line or stop sign from the map, or the
  driving model planning a stop, only lets it start a little sooner — it never
  starts the close-up by itself with no stopping lead.
* A lead that slows and keeps rolling (a crawl, a slow farm vehicle) is left
  to the normal follow law.
* Braking is never harsher than before: the stop is planned as one gentle,
  constant decel to the 3.0 m point, and the regime only takes over once that
  decel is inside about 0.8–1.2 m/s² (Pre-AP regen tops out near 1.5). Before
  that the normal follow law runs.
* Safety floor: a physics check always keeps enough braking to stop at least
  2.5 m behind where the lead will stop; the existing hard-decel floors (FCW,
  forced decel, Gap Lock, crossing vehicles) are untouched.
* When the lead pulls away, the car moves off with it and the gap grows back
  to your normal follow distance.

## Where it lives

* `selfdrive/controls/lib/stop_gap.py` — the whole feature (`StopGap`).
  The settle distance is the single constant `STOP_GAP_SETTLE_M = 3.0`.
* One hook in `unified_lead.py` (`UnifiedLeadController.step`), plus planner
  plumbing in `longitudinal_planner.py`: param read, the light/sign hint, and
  letting the stop gap own the "should stop" flag so the MPC's 6 m stop point
  does not cut the approach short.
* The global `STOP_DISTANCE_M` (6 m) is unchanged; Gap Lock bypasses Stop Gap.

## Turning it off

`NAPStopGap = 0` restores the previous behavior exactly.

```bash
echo -n 0 > /data/params/d/NAPStopGap
```

## Known trade-offs

* A lead that brakes hard and then holds a low speed (e.g. 8 mph) is followed
  closer for a moment (about 7–9 m instead of 12–20 m), because it looked like
  it was stopping; the gap then opens back up.
* From 3 m the move-off at green is a little slower to build speed — that is
  the existing follow law's gentle ramp near its target, not new logic.
