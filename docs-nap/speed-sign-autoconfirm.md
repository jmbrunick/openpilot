# Speed-sign tiered auto-confirm, school and construction signs (ev-alpha)

Status: **daytime auto-confirm default ON** (`NAPSpeedSignAutoConfirm` 1, Justin Dec 17 2026); **night auto-confirm default OFF** (`NAPSpeedSignAutoConfirmNight` 0).
Module: `openpilot/selfdrive/nap/speed_sign_autoconfirm/` (tiers.py, context.py, hook.py). The only
speedsignd changes are the hook calls: `on_read` per read, `proposal_fields` on a burst release, and `tick` per loop.

## Params
| param | type / default | what |
|---|---|---|
| NAPSpeedSignAutoConfirm | BOOL 1 | tiered auto-confirm master switch |
| NAPSpeedSignAutoConfirmHigh | FLOAT 0.95 | T_high: tier 1, confirms on the sign alone |
| NAPSpeedSignAutoConfirmLow | FLOAT 0.85 | T_low: tier-2 floor (OSM / Tesla window) |
| NAPSpeedSignAutoConfirmWindowMph | INT 5 | tier-2 window, inclusive, either direction: the sign must be within this many mph of the limit that raw OSM and the Tesla base **agree on** (both known and equal). Justin Dec 9 2026: was 15, and either map was enough |
| NAPSpeedSignConstructionTemp | BOOL 0 | apply a solid construction read as a this-drive Temp limit |
| NAPSpeedSignAutoConfirmNight | BOOL 0 | allow tier 1 / 2 auto-confirm at night / unknown daylight too |

The existing `NAPSignAutoConfirm` (exact OSM / Tesla match) is unchanged, except that it now also skips school and construction reads.

## Decision (tiers.py)
- **School** (SCHOOL panel seen on any read of the track): never auto-confirms, in either tier. The prompt stays for the driver.
- **Construction** (solid orange block): never `request_override`, so it is never saved to `map_speed_overrides.json`.
  With ConstructionTemp=1, a solid read (2 agreeing reads, conf >= T_low, no conflict) goes through
  `mapd/temp_limit.request_temp`: this road, this drive, never persisted. That happens only when the
  sign mph is at or below the current published limit, so it can never raise MAX. Otherwise it stays manual.
- Tier 1 and tier 2 both need >= 2 agreeing burst reads, no read naming another mph, and the context check having run.
  The confidence used is the **lowest** of the agreeing reads.
- **Tier 1**: conf >= T_high confirms on the sign alone (no map check, no wait).
- **Tier 2** (Justin Dec 9 2026, both-maps rule): T_low <= conf < T_high, the car 60–400 m past the read on the same heading,
  raw OSM and the debounced Tesla base are **both known and equal to each other**, and the sign is within
  NAPSpeedSignAutoConfirmWindowMph (default 5, inclusive, either direction: 5 passes, 10 fails) of that agreed limit.
  If either map is missing, or the two maps disagree, the prompt stays manual.
  The stored override source stays `sign_auto_osm` (mapd only accepts auto = tesla / osm / sign).

## Dec 13 2026: daytime-only, digit-reader agreement, no repeat prompts for a confirmed road
Justin approved three additions (all still behind NAPSpeedSignAutoConfirm = 0). All logic is in the module; the only speedsignd
change is passing the GPS clock to the existing tick call (one argument) and widening the hook import.

**1. Daytime only (tier 1 and tier 2).** speedsignd only ever sees the sign crop (mostly sign face), never a whole frame, so it has no
frame-brightness signal. The signal already on the device is the sun: `daylight.py` computes solar elevation with
`controls/lib/lat_low_visibility.solar_position` (about 1 degree) from the GPS fix and GPS clock.
- Daytime = sun at least **3.0 degrees above the horizon** (`DAY_SUN_ELEV_MIN_DEG`, inclusive). That leaves roughly the first and last
  10-30 minutes of daylight manual. The offline night set (frame luma < 65) includes dusk, and civil twilight is at -6 degrees.
- Night -> `MANUAL, reason=night`. No usable GPS clock (none yet, fix older than 10 s) or no position -> `MANUAL, reason=daytime_unknown`.
  `tiers.decide` fails closed: without `daytime=True` there is no tier-1 / tier-2 confirm.
- Construction Temp and the school block are unchanged and do not depend on daylight.
- Not validated against real prompts yet: the sun elevation is logged on every prompt (`sun_elev`) so the 3-degree line can be checked.
  The older NAPSignAutoConfirm exact-match path (separate param, off) has no daylight gate.

**2. Digit-reader agreement.** Shared field names with the speed-sign-digit-reader branch: `Proposal.digit_mph`, `digit_conf`, `digit_agree`
(passed through `PlateState.propose(extra=...)`; `hook.proposal_fields(..., digit={...})` fills them, `hook.digit_fields` computes agree@0.5: same mph and conf >= 0.5).
- `digit_agree is False` (the digit reader ran and read something else) is **always** `MANUAL, reason=digit_disagrees`, in both tiers and for construction Temp.
- `digit_agree is None` (no digit reader on this build) depends on `hook.REQUIRE_DIGIT_AGREE` / `decide(require_digit_agree=...)`:
  **False (shipped default)**: not blocked, so this branch behaves as before apart from the daylight gate. **True**: `MANUAL, reason=digit_missing`.
  Flip it to True when speed-sign-digit-reader lands, so every auto-confirm needs both readers.
- Offline basis (Dec 13 label-clean re-score, unseen signs): daytime v8 + digit reader agree@0.5 = 0 wrong in 2,653 test+hold and 2,929 val frames; night is still ~5% wrong, which is why night stays manual.

**3. No repeat prompt for a road that is already confirmed.** mapd already reports it: `liveMapDataNAP.source == "sign"` with a valid
`speedLimit` means the car is inside a stored override section (a manual Yes or an earlier auto-confirm; Temp reports "temp" and does not count).
- When that limit rounds to the read mph **and** `liveMapDataNAP.wayId` equals the way the sign was read on, `decide` returns `SKIP, reason=already_confirmed`.
  The hook closes the prompt (last_close outcome `already_confirmed`, the same read is not asked again) and stores nothing, day or night.
  It only acts while NAPSpeedSignAutoConfirm is on; with it off the shadow decision is still logged.
- A different mph, no confirmed override, a different way, or a school / construction sign still prompts normally.
- Timing: the section starts at the sign, so a repeat sign usually closes a moment after the car passes it (or right away when the previous section had the same mph).
  The driver may see the prompt briefly before it closes.

### Night toggle (Dec 13 2026 follow-up)
`NAPSpeedSignAutoConfirmNight` (persistent BOOL, default 0) is added now so a later night rollout needs only the param, not a new build.
- 0 (default): exactly the daytime-only behavior above. Dusk/night (sun < 3.0 deg) and unknown daylight stay manual.
- 1: tier 1 / tier 2 may auto-confirm at night and when daylight is unknown too. Only the daylight block is lifted: the school block, construction Temp,
  the both-maps-agree tier-2 rule, the 60-400 m gate, the digit-reader agreement gate and the already-confirmed skip stay in force.
  It does nothing on its own: `NAPSpeedSignAutoConfirm` must also be on. Keep it 0 until night is validated (night is still ~5% wrong even with digit agreement).
- It has a settings toggle: NAP settings > Speed Sign > Speed Sign Reader > "Auto-Confirm at Night" (see Sign Reader submenu below). prompts.jsonl logs `allow_night` per prompt.
- The param list lives in the compiled native params library, so this takes effect once the device rebuilds that library.

## Data log (always on, about 300 B per prompt, 8 MB cap)
`/data/media/0/nap/speedsign_feedback/prompts.jsonl` gets one row per closed prompt with these fields:
- mph, conf, agree_conf, reads, conflict
- school, construction, ctx_known
- sun_elev (degrees), digit_mph, digit_conf, digit_agree, require_digit
- osm, tesla, limit at the read
- what the tiers would decide, and the outcome (yes / no / temp / timeout / replaced / auto_* / already_confirmed)

This is the validation set: driver Yes means correct, No means wrong.

## Dec 8 2026 offline analysis (v8 reader, speedsign-train dataset_d11)
Scripts: /workspace/ev-speed-sign-autoconfirm-work/analysis (dump.py, conf.py, event.py, feat3.py, validate_ctx.py).
Crops follow the device capture rule (3x box, 240–480 px -> 320) and the reader class score >= 0.40, like eval_cap3.
Test = held-out routes 17a 18f 1a9 1ae 1df 1e8 1e9 1ea 1f4 1f9.

**Frame-level, test (2,918 regular-limit boxes, 1,646 negatives / school / unreadable)**
| conf >= | correct | wrong | precision | 95% low | recall |
|---|---|---|---|---|---|
| 0.85 | 2420 | 56 | 0.977 | 0.971 | 0.83 |
| 0.90 | 1616 | 29 | 0.982 | 0.975 | 0.55 |
| 0.92 | 604 | 11 | 0.982 | 0.968 | 0.21 |
| 0.94 | 47 | 0 | 1.000 | 0.924 | 0.016 |

"Wrong" excludes school signs read as plain limits: 45 of the 49 school frames on test score >= 0.85. Those are handled by the school check.

**Pass-level, device-like burst** (every 3rd frame, 2 agreeing reads), test 192 sign passes / val 208:
| rule | test ok / bad | val ok / bad |
|---|---|---|
| 2 reads, max >= 0.85 | 169 / 5 | 188 / 7 |
| 2 reads, min >= 0.85, max >= 0.90 | 149 / 4 | 170 / 4 |
| 2 reads, min >= 0.90, max >= 0.93 | 43 / 2 | 59 / 0 |

Every wrong-digit misread that survives is within 15 mph of the true limit: 50->60, 25->40 and 55->65.
So the 15 mph window **cannot** catch them. It only catches non-speed-sign reads, when the map limit is far from the misread.
No threshold reaches near-zero false positives with useful recall. The v8 class score tops out around 0.955, so T_high 0.95 makes tier 1 effectively dormant.

**School / construction context** (shipped context.py through the NV12 path; tuned on the same data, so in-sample):
- School: 25 of 31 school passes found. 42 of 1,086 regular passes flagged school (3.9%; they just stay manual).
- Construction: 2 of 2 construction speed signs found (17c WORK ZONE 55, 18a orange-plate 35). 0 of 1,086 regular passes flagged.
  The 1,086 include sunset, autumn-foliage, sodium-light and brake-light scenes.

## Dec 9 2026: tier-2 window 5 mph vs 15 mph (inclusive)
Map limits come from the `liveMapDataNAP` rows in the qlogs stored on the box (2800 segments). For each released sign pass,
the map snapshot is taken 3–20 s after the first read, i.e. once the car is past the sign, matching the tier-2 gate.
A pass counts as "with map" when raw OSM or the debounced Tesla base is known there.

Tier-2 band = 2 agreeing reads, lowest agreeing conf 0.85–0.95, no conflicting read. School-flagged and construction passes
are excluded (manual). "Eligible" = the remaining tier-2 passes.
| split | eligible | with map | window | auto correct | auto WRONG | precision [95% low] | correct → manual | wrong blocked |
|---|---|---|---|---|---|---|---|---|
| test | 110 | 45 | 5 | 40 | 2 | 0.952 [0.842] | 3 / 43 | 0 / 2 |
| test | 110 | 45 | 15 | 43 | 2 | 0.956 [0.852] | 0 / 43 | 0 / 2 |
| val | 135 | 64 | 5 | 59 | 1 | 0.983 [0.911] | 4 / 63 | 0 / 1 |
| val | 135 | 64 | 15 | 62 | 1 | 0.984 [0.915] | 1 / 63 | 0 / 1 |

- **Wrong-digit reads blocked by 5 mph: 0.** Both test errors are 50 read as 60 where Tesla says 60 (OSM 55 and 60): the map agrees with the misread.
  The val error is 55 read as 65 with Tesla 60 (5 away, inclusive). Two other wrong passes on test had no map limit, so they stay manual either way.
- **Correct reads sent to manual by 5 mph:** 3 of 43 on test, 4 of 63 on val (at 15 mph: 0 and 1).
  These are correct reads where both maps are 10–30 mph off (e.g. a 35 sign with OSM 25, a 40 sign with maps 55, a 30 sign with maps 60).
- **Coverage is thin:** only 41% of eligible test passes and 47% of val passes have an OSM or Tesla limit 3–20 s past the sign.
  raw OSM is logged as 0 in many segments. Many passes have no local qlog at all.
- The 15 mph window result here differs slightly from the Dec 8 pass table because the school check now removes school passes.

## Dec 9 2026: tier 2 needs OSM and Tesla to agree (both known, equal, sign within 5 mph)
Justin's rule: tier 2 auto-confirms only when both maps have a limit, the two limits are equal, and the reading is
within 5 mph of that agreed limit (inclusive, either way). Otherwise it falls back to the normal prompt.
Replayed with the shipped `tiers.decide` on `pass_rows_ctx.json` (script `both_maps_replay.py`), tier-2 band only
(2 agreeing reads, lowest agreeing conf 0.85–0.95, no conflicting read; school, construction and unknown-context passes
are manual either way).

| split | tier-2 rule | auto correct | auto WRONG |
|---|---|---|---|
| test | within 5 of either map (before) | 40 | 2 |
| test | **both maps agree + within 5** | **24** | **1** |
| val | within 5 of either map (before) | 59 | 1 |
| val | **both maps agree + within 5** | **31** | **0** |

- **Blocked wrong reads:** the test 50 read as 60 with OSM 55 / Tesla 60, and the val 55 read as 65 with OSM 50 / Tesla 60.
- **Remaining wrong read (test, `1f9_27_0720`):** a real 50 sign read as 60, where OSM and Tesla both said 60.
  Both maps were wrong the same way as the reader, so no map cross-check can catch it.
- **Cost:** fewer correct reads auto-confirm (test 40 → 24, val 59 → 31). The rest get the normal prompt.
- Everything stays default OFF (`NAPSpeedSignAutoConfirm` 0) until the prompts.jsonl drive data validates it.

## Sign Reader submenu (Dec 13 2026)
The existing NAP settings submenu **NAP > Speed Sign > Speed Sign Reader** now has toggles for the PR #445 params
(Auto-Confirm Speed Signs default On since Dec 17 2026; Auto-Confirm at Night and Construction Sign Temp Limit default Off). Nothing was moved; the older sign-reader toggles were already in this submenu.
| toggle | param |
|---|---|
| Auto-Confirm Speed Signs | NAPSpeedSignAutoConfirm |
| Auto-Confirm at Night | NAPSpeedSignAutoConfirmNight |
| Construction Sign Temp Limit | NAPSpeedSignConstructionTemp |

The threshold params (High, Low, WindowMph) stay param-only.
