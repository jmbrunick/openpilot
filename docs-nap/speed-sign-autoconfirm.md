# Speed-sign tiered auto-confirm, school and construction signs (ev-alpha)

Status: **default OFF**. Manual Yes/No stays until the thresholds are validated on ev-alpha drive data.
Module: `openpilot/selfdrive/nap/speed_sign_autoconfirm/` (tiers.py, context.py, hook.py). The only
speedsignd changes are the hook calls: `on_read` per read, `proposal_fields` on a burst release, and `tick` per loop.

## Params
| param | type / default | what |
|---|---|---|
| NAPSpeedSignAutoConfirm | BOOL 0 | tiered auto-confirm master switch |
| NAPSpeedSignAutoConfirmHigh | FLOAT 0.95 | T_high: tier 1, confirms on the sign alone |
| NAPSpeedSignAutoConfirmLow | FLOAT 0.85 | T_low: tier-2 floor (15 mph OSM / Tesla window) |
| NAPSpeedSignConstructionTemp | BOOL 0 | apply a solid construction read as a this-drive Temp limit |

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
- **Tier 2**: T_low <= conf < T_high, the car 60–400 m past the read on the same heading, and the sign within 15 mph
  (inclusive) of raw OSM **or** the debounced Tesla base. With neither map known, it stays manual.

## Data log (always on, about 300 B per prompt, 8 MB cap)
`/data/media/0/nap/speedsign_feedback/prompts.jsonl` gets one row per closed prompt with these fields:
- mph, conf, agree_conf, reads, conflict
- school, construction, ctx_known
- osm, tesla, limit at the read
- what the tiers would decide, and the outcome (yes / no / temp / timeout / replaced / auto_*)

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
