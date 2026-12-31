// jmbrunick NAP fork params. Included inside the keys initializer in
// common/params_keys.h, so entries here are plain map entries.
// Keep fork-only keys here, not in params_keys.h (smaller upstream diff).
    {"NAPBookmarkRequest", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT}},
    {"NAPBookmarkRecording", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT}},
    // Stock Follow Distance 1–7. Stalk behind a radar lead writes this
    // (Hypermile On or Off). Driving Mannerisms slider stays visible.
    // City (<~50 mph) and highway (>~50 mph) Follow Distance 1–7. Migrated
    // from NAPFollowDistance on first use. Mannerisms always; not Hypermile.
    {"EVFollowDistanceCity", {PERSISTENT, INT, "4"}},
    {"EVFollowDistanceHwy", {PERSISTENT, INT, "4"}},
    {"EVFollowDistanceSplitMigrated", {PERSISTENT, BOOL, "0"}},
    // One-shot Follow Distance HUD. card sets on every stalk persist
    // (including a tip already at 1 or 7). selfdrived consumes and
    // holds the toast ~1.5 s. Not a preference.
    {"NAPFollowHudPending", {CLEAR_ON_MANAGER_START, BOOL, "0"}},
    // Settings → NAP → Driving Mannerisms → Hypermile. Default Off.
    // On: comfort-biased eco-snap (Adaptive Accel, Cap/Follow,
    // Early lookahead, Accel 1 lazy climb) — early light ease, not max
    // regen bite. Restore those knobs on Off. Soft-lat / DM / blinker /
    // stock 1–7 Follow Distance unchanged (Hypermile does not own follow).
    {"EVHypermile", {PERSISTENT, BOOL, "0"}},
    {"EVHypermileSaved", {PERSISTENT, STRING}},
    // Opt-in mileage defer. Default Off. Inert unless Hypermile is On.
    // Lowers the Cap/Follow posted target by a fixed 15 mph (75→60).
    // Does not stack with the eco −5 offset. Never exceeds posted.
    {"EVHypermileStepDown", {PERSISTENT, BOOL, "0"}},
    // Hypermile sub-toggle. Default On. Inert unless Hypermile is On.
    // IMU-pitch climb hold + crest/downhill ease. No maps-elevation lookahead.
    // Never raises HUD MAX. Lead / MPC brake still wins.
    {"EVHypermileHillClimb", {PERSISTENT, BOOL, "1"}},
    // Curve-follow (continuous curve term in the longitudinal planner).
    // 0 = off, 1 = shadow (compute + log only; old preview and CurveMaxHold
    // stay in force), 2 = active (replaces the preview, retires the
    // CurveMaxHold MAX cap). Default 1.
    {"EVCurveFollow", {PERSISTENT, INT, "2"}},  // nap-alpha test: active
    // Curve speed scale (nap/curve_speed/scale.py). Default 1.12 = bends are taken 12% faster
    // (about +25% cornering force; speed goes with the square root). 1.0 = the stock tables.
    // Applies to curve follow, the reactive curve cap, and the cornering +a limit. The steering
    // ceiling (2.8 m/s^2) is not scaled. Range 0.8-1.25. Longitudinal only.
    {"EVCurveSpeedScale", {PERSISTENT, FLOAT, "1.12"}},
    // EVTurnModelEarlySlow (default On): on a sharp low-speed turn the model's filtered braking
    // may start the slowdown early (never below our corner speed; lead / gap lock / roundabout off;
    // the curve ceiling stays the backstop). See nap/turn_model/early_slow.py.
    {"EVTurnModelEarlySlow", {PERSISTENT, BOOL, "1"}},
    {"EVSightCap", {PERSISTENT, INT, "1"}},
    // Settings → NAP → Driving Mannerisms → Roundabout Steering Assist.
    // Pre-AP, default Off. Near / on a mapped OSM ring, blends the model's
    // curvature toward the lane's circle curvature (map-match confidence
    // weighted; camera keeps lane edges; driver torque overrides as today).
    {"EVRoundaboutAssist", {PERSISTENT, BOOL, "0"}},
    // Settings → NAP → Driving Mannerisms → Roundabout Template Steering.
    // Pre-AP. Default On on nap-alpha (testing). Steers a mapped single-lane
    // ring along the driver's own line (nap_roundabout_template.py).
    {"EVRoundaboutTemplate", {PERSISTENT, BOOL, "1"}},
    // Settings → NAP → Driving Mannerisms → Roundabout 20 mph Cap. Pre-AP.
    // While the template steers at <= 21 mph: 4.0 m/s^2 lateral limit in
    // openpilot, opendbc and panda (0x561 bit 0x04). Needs the panda reflash.
    {"EVRoundaboutCap20", {PERSISTENT, BOOL, "1"}},
    // mapd → controlsd: fitted ring geometry of the hinted roundabout (JSON).
    {"NAPRoundaboutRing", {CLEAR_ON_MANAGER_START, JSON}},
    // controlsd -> modeld: the ring assist is latched on a ring; DesireHelper ignores stalk tips (no ALC) while true.
    {"NAPRoundaboutLatched", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    // Settings → NAP → Driving Mannerisms → One-Pedal Long. Default Off.
    // Pedal mode: gas rising from rest kicks software long off (silent
    // pause, like brake). After RELEASE, lift/near-zero accel is Tesla
    // regen through interceptor pass-through — not a GAS_COMMAND rewrite.
    // Off = stock gas override + A+B/A3 resume climb.
    {"EVOnePedalLong", {PERSISTENT, BOOL, "1"}},
    // Internal car-interface mirror of EVOnePedalLong for opendbc (nap_conf.py).
    {"NAPOnePedalLong", {PERSISTENT, BOOL, "1"}},
    {"EVAdaptiveAccel", {PERSISTENT, BOOL, "1"}},
    // Settings → NAP → Driving Mannerisms → Gap lock. Default Off.
    // Pedal mode: 2 s engage-stalk hold latches radar dRel (long may be paused).
    {"EVGapLock", {PERSISTENT, BOOL, "1"}},
    {"EVGapLockAuthority", {PERSISTENT, BOOL, "1"}},
    // Settings → EV → Speed & Following → Co-op Braking. Default On.
    // Pedal mode: a brake press while openpilot is already slowing (last 1.5 s)
    // pauses longitudinal and keeps the set speed; lifting off resumes it.
    // Off = brake drops longitudinal until a stalk SET, as before.
    {"EVCoopBraking", {PERSISTENT, BOOL, "1"}},
    // Gap lock stalk bump (gap_lock_bump.py). Not preferences.
    // Active: planner writes on lock on/off; card reads once per stalk gesture.
    // Bump: card writes seq*10+code per tip (1 closer, 2 farther, 3 full press).
    {"NAPGapLockActive", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL, "0"}},
    {"NAPGapLockBump", {CLEAR_ON_MANAGER_START, INT, "0"}},
    {"NAPRadarIgnoreSensorDirty", {PERSISTENT, BOOL, "1"}},
    // Companion Dash process. Default On. Off stops nap_dash without
    // blocking engage (process is optional / non-critical).
    {"EVDashEnabled", {PERSISTENT, BOOL, "1"}},
    // OSM map speed → HUD MAX. Mode: 0=off 1=display 2=cap 3=follow. Lookahead 2=normal. Accel 5=default.
    {"EVMapSpeedMode", {PERSISTENT, INT, "3"}},
    {"EVMapSpeedOffsetMph", {PERSISTENT, INT, "0"}},
    {"EVMapSpeedLookahead", {PERSISTENT, INT, "2"}},
    {"EVMapSpeedAccel", {PERSISTENT, INT, "5"}},
    {"EVMapSpeedDbPath", {PERSISTENT, STRING}},
    {"EVMapSpeedDbRevision", {PERSISTENT, STRING}},
    {"EVMapSpeedDbSha256", {PERSISTENT, STRING}},
    // Pre-AP 0x45 stalk wiper/high-beam. Default 0 = today's forwarded stalk.
    // Wiper UI: 0=off 3=auto. Legacy 1=int / 2=on coerce to Off.
    // Auto overlays collar INTERVAL1 while on, in Drive/Reverse, moving,
    // and the 3X ROAD camera sees rain or ice/frost.
    // Beam: 0/1 leave stalk, 2=high (low nibble 4).
    // DAS wiper/beam fields stay 0. No auto headlights.
    {"EVWiperSpeed", {PERSISTENT, INT, "0"}},
    // One-shot Wipers Off/Auto HUD. card/body sets on collar 0→1→0 toggle.
    // selfdrived consumes and holds the toast ~2.5 s. Not a preference.
    {"NAPWiperHudPending", {CLEAR_ON_MANAGER_START, BOOL, "0"}},
    // Auto wiper sensitivity 0–4. Mid 2 = baseline. Lower = wipe sooner /
    // more often (more dry). Higher = tolerate more film (more wet).
    {"EVWiperSensitivity", {PERSISTENT, INT, "2"}},
    // Live Auto-wiper status (~1 Hz Params.put). STRING so unknown-key put
    // cannot fail silently. No CLEAR_ON_ONROAD: loggerd embeds Params in qlog
    // InitData at route start (same snapshot copied into each segment), so an
    // onroad wipe would hide this from Connect qlog digs. Last 1 Hz line must
    // survive into the next snapshot. Still cleared on manager start.
    {"NAPWiperRainStatus", {CLEAR_ON_MANAGER_START, STRING}},
    {"EVHighLowBeam", {PERSISTENT, INT, "0"}},
    // On-drive MUTCD speed-sign JSONL logger. Default off. Log-only: no sqlite,
    // no vCruise / HUD MAX, no osm.org. Process: speedsignd.
    {"EVSpeedSignLog", {PERSISTENT, BOOL, "1"}},
    {"EVSignOthers", {PERSISTENT, BOOL, "0"}},
    // Shadow digit reader (nap/speed_sign_digit): CRNN reads the top YOLO hit and logs digit_mph / digit_agree.
    // Default OFF. Log-only: never changes the plate, prompt or confirm. Weights /data/media/0/nap/digit_crnn.onnx.
    {"EVSignDigitReader", {PERSISTENT, BOOL, "0"}},
    // Missed-sign crop logger (speedsignd/missed_log.py). Default OFF, same as EVSignDigitReader:
    // no JPEG and no JSONL until this is 1. Ring-capped under /data/media/0/nap/missed_signs/.
    {"NAPSignMissedLog", {PERSISTENT, BOOL, "0"}},
    // Tesla Pre-AP map limit (CAN 0x238 mux 3 / 0x2F8) into liveMapDataNAP + review flags. Default off.
    {"EVTeslaLimitEnable", {PERSISTENT, BOOL, "0"}},
    // Tesla Map Limit First. Default ON. The Tesla base map limit (0x238 mux 3, held 3 s at conf >= 90)
    // becomes the current limit: confirmed sign > Tesla-learned section > Tesla base > OSM. Also learns
    // where Tesla disagrees with OSM (tesla_learned_limits.json) for the lookahead. Runs the CAN read on
    // its own; EVTeslaLimitEnable only adds the both-maps review notes. MPP is never used.
    {"EVTeslaLimitPrimary", {PERSISTENT, BOOL, "1"}},
    // Auto-confirm a located sign read that matches raw OSM or the Tesla base limit. Default off.
    {"EVSignAutoConfirm", {PERSISTENT, BOOL, "0"}},
    // Tiered speed-sign auto-confirm (nap/speed_sign_autoconfirm). Default ON for daytime (Justin Dec 17 2026).
    // Night / unknown daylight stays manual unless EVSpeedSignAutoConfirmNight is on. Tier 1: conf >= High + 2 agreeing reads confirms on the sign alone.
    // Tier 2: Low <= conf < High confirms only when raw OSM and the Tesla base limit are both known and equal,
    // and the sign is within WindowMph (default 5, inclusive) mph of that agreed limit (Justin Dec 9 2026).
    // School signs never auto-confirm. Construction (orange) signs are never saved to the map; with
    // ConstructionTemp they apply as a this-drive Temp limit that never raises the current limit.
    {"EVSpeedSignAutoConfirm", {PERSISTENT, BOOL, "1"}},
    {"EVSpeedSignAutoConfirmHigh", {PERSISTENT, FLOAT, "0.95"}},
    {"EVSpeedSignAutoConfirmLow", {PERSISTENT, FLOAT, "0.85"}},
    {"EVSpeedSignAutoConfirmWindowMph", {PERSISTENT, INT, "5"}},
    {"EVSpeedSignConstructionTemp", {PERSISTENT, BOOL, "0"}},
    // 0 (default): auto-confirm stays daytime-only; night / unknown daylight -> manual. 1: tier 1 / 2 may also
    // auto-confirm at night (every other gate unchanged). Reserved for when night is validated; keep 0 for now.
    {"EVSpeedSignAutoConfirmNight", {PERSISTENT, BOOL, "0"}},
    {"EVSignReadDistM", {PERSISTENT, FLOAT, "40"}},  // speed sign read distance floor, 15-60 m
    {"NAPSpeedSignConfirmed", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    // PR #391 speed limit source selection. PreferOsm: global source toggle (On = OSM over Tesla; confirmed
    // signs / manual entries still win). OsmFallback: Tesla vs tagged OSM over 20 mph -> OSM + review flag.
    // Manual: LIMIT-plate long-press popup -> mapd (confirmed row from the car's spot, both directions, never behind).
    {"EVSpeedLimitPreferOsm", {PERSISTENT, BOOL, "0"}},
    {"EVSpeedLimitOsmFallback", {PERSISTENT, BOOL, "1"}},
    // Max Speed Updates Map Limit: On = a stalk MAX change is the cruise target now (Cap too) and,
    // after MAX is unchanged for 10 s, is saved as this road's manual map limit. Default On (alpha test).
    {"EVMaxSpeedUpdatesMap", {PERSISTENT, BOOL, "1"}},
    {"NAPSpeedLimitManual", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"NAPSpeedSignClearOverride", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},  // remove the Yes override where the car is now
    {"NAPSpeedSignAnswer", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},  // v2.3 HUD Yes/No -> speedsignd plate
    // Open speed-sign Yes/No, so nap_dash can show the same prompt. Display + map only.
    {"NAPSpeedSignPrompt", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    // Speed-sign Temp: HUD/MCU Temp -> mapd (this drive only, never saved), and mapd's
    // Temp status for the MCU page. Both cleared on manager start and offroad.
    {"NAPSpeedSignTemp", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"NAPSpeedSignTempState", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    // Soft wheel lateral handoff. Default ON. Yield on driver intent
    // (sustained torsion + aligned rate + hands on). Stay yielded while
    // handsOnLevel >= 1; blend after ~80 ms hands-off. Hard brake during
    // yield fully cancels. Settings can turn Off.
    {"EVDriverLatHandoff", {PERSISTENT, BOOL, "1"}},
    // Settings -> EV -> Steering -> Handoff Style. 0 = Release (push to take,
    // release to give back), 1 = Blend (torque blend + mirrored return). Default Blend.
    {"EVLatHandoffMode", {PERSISTENT, INT, "1"}},
    // Low-visibility lateral back-off. Default On. When lane/road-edge
    // confidence collapses with a wide path, or road-camera exposure
    // collapses (sooner if the sun is low and ahead), lateral eases
    // toward the driver and the HUD says Low visibility. Longitudinal
    // stays engaged. Off = stock lateral, no alert.
    {"EVLowVisBackoff", {PERSISTENT, BOOL, "1"}},
    // After a ~2 s push away from a radar cone line, the soft-handoff
    // re-take holds that lateral offset instead of blending onto the
    // model path. Default On. Longitudinal is unchanged.
    {"EVConeLineHold", {PERSISTENT, BOOL, "1"}},
    // NAP lane-center trim (selfdrive/nap/lane_center_trim): slow, capped curvature that removes a
    // steady left/right offset from lane centre. Default On.
    {"EVLaneCenterTrim", {PERSISTENT, BOOL, "1"}},
    // Off-road notice after a drive where lane-center trim neared its cap.
    {"Offroad_LaneCenterTrim", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    // NAP lane-change fade hold (selfdrive/nap/lc_fade_hold): a tipped lane change that has already moved
    // >= 1.0 m toward the new lane, with lat on throughout and no opposing torque, is not cancelled when
    // the lane lines fade; it is held up to 6 s from the start. Default On. Off = 1 s fade cancel.
    {"EVLaneChangeFadeHold", {PERSISTENT, BOOL, "1"}},
    // NAP radar/vision split (selfdrive/nap/radar_vision_split): radar prefer no longer keeps a stationary
    // radar track as leadOne once a confident camera lead is >= 12 m beyond it and moving >= 3 m/s faster
    // for 0.5 s (overhead signal arm / sign gantry read as a stopped lead, Dec 8 11:58 AM FCW). Default On.
    {"EVRadarVisionSplit", {PERSISTENT, BOOL, "1"}},
    // NAP radar-camera auto-alignment (selfdrive/nap/radar_align): learns radar yaw + lateral
    // offset vs camera-confirmed leads on straight roads, persists across drives, corrects yRel,
    // and shows a once-per-drive informational alert when physical adjustment is needed. Default On.
    {"EVRadarAutoAlign", {PERSISTENT, BOOL, "1"}},
    {"EVRadarAutoAlignState", {PERSISTENT, JSON}},
    // NAP sharp-turn off-tracking guard (selfdrive/nap/sharp_turn_offtrack): delays turn-in by ~1.2 m of road in
    // sharp turns under 25 mph so the inside rear wheel clears the curb. Zero effect on highways. Default On.
    {"EVSharpTurnOfftrack", {PERSISTENT, BOOL, "1"}},
    // NAP cone_avoid (selfdrive/nap/cone_avoid): 0 Off, 1 Log-only, 2 Active. Default Log-only.
    {"EVConeAvoid", {PERSISTENT, INT, "1"}},
    // Max lateral shift away from cones, m (clamped 0..2). Raise later as confidence grows.
    {"EVConeAvoidMaxShiftM", {PERSISTENT, FLOAT, "1.0"}},
    // Target gap cone-to-car-edge, m (clamped 0.5..2).
    {"EVConeAvoidMinClearM", {PERSISTENT, FLOAT, "1.0"}},
    // Log-only cone-line detector (coneLineNAP in the qlog). Default On.
    // Off stops the publish; the hold then sees no line. Does not steer.
    {"EVConeLineLog", {PERSISTENT, BOOL, "1"}},
    // Log-only radar obstacle detector (pathObstacleNAP). Default On.
    // Animals, people, and solid debris in or beside the lane. Does not
    // brake or steer. Off stops the log and the chime.
    {"EVObstacleLog", {PERSISTENT, BOOL, "1"}},
    // Chime when radar and vision agree something solid is in the lane
    // or stepping into it, and for an animal or a person near the road.
    // Default On. A still mailbox or post on the shoulder stays quiet.
    // Does not brake, steer, or change engagement.
    {"EVObstacleChime", {PERSISTENT, BOOL, "1"}},
    {"EVObstacleBrake", {PERSISTENT, BOOL, "0"}},
    // Ding when a red light turns green while stopped in Drive (stoplightd,
    // road camera only). The HUD also flags the red. Default On. Does not
    // brake, steer, or change engagement. Off stops the camera reads.
    {"EVStoplightChime", {PERSISTENT, BOOL, "1"}},
    // Lane-specific green light cautious auto-resume when first in line (no lead).
    // Default On on ev-alpha.
    {"EVLaneGreenResume", {PERSISTENT, BOOL, "1"}},
    // card -> stoplightd: {"intent": "off"|"left"|"right"|"hazard", "t": monotonic}
    {"EVStoplightBlinker", {CLEAR_ON_MANAGER_START, JSON}},
    // card -> plannerd: {"t": monotonic} of a lane-green auto-resume launch (gentle accel ramp)
    {"EVLaneGreenLaunch", {CLEAR_ON_MANAGER_START, JSON}},
    // Learn missing stop signs & stoplights during unmapped 10->5 mph slows
    // (starts in record-only pending mode). Default On on ev-alpha.
    {"EVLearnStopsEnabled", {PERSISTENT, BOOL, "1"}},
    // Flashing red beacon (upper / lower flashing red) treated as a stop sign:
    // red, no red, red again at a steady blink, no green / yellow. At a stop sign
    // or flashing red, dropping below 1 mph and then releasing the brake lets the
    // car go. Default On on ev-alpha.
    {"EVFlashingRed", {PERSISTENT, BOOL, "1"}},
    // stoplightd -> card / plannerd: {"flashing": bool, "t": monotonic}
    {"EVFlashingRedState", {CLEAR_ON_MANAGER_START, JSON}},
    // card -> plannerd: {"t": monotonic} of a qualified brake release at a stop sign / flashing red
    {"EVFlashingRedDeparted", {CLEAR_ON_MANAGER_START, JSON}},
    // Settings → NAP → Driving Mannerisms → Quiet Chimes. Default On.
    // Everyday chimes and prompts play at the EVQuietChimesLevel preset of
    // the usual (ambient-scaled) volume, with a small floor so they stay audible. Take Control
    // Immediately and collision warnings (FCW / AEB) stay at full volume.
    // Other warningSoft alerts (soft-disable) are quieted when alertType
    // distinguishes them from FCW.
    {"EVQuietChimes", {PERSISTENT, BOOL, "1"}},
    // Settings → EV → Driving → Alerts & Display → Quiet Chimes Volume
    // (shown only while Quiet Chimes is On). INT 0..3:
    // 0 Ninja 15%, 1 Whisper 35% (default), 2 Polite 55%, 3 Nag 75%.
    // Unset or out-of-range values act as Whisper. Take Control Immediately
    // and collision warnings stay at full volume on every preset.
    {"EVQuietChimesLevel", {PERSISTENT, INT, "1"}},
    // Settings → NAP → Driving Mannerisms → Screen Muting. Default On.
    // Onroad, the screen goes black except for the MAX (set) speed and the
    // speed limit in a dim silver, and the backlight drops a little. Alerts
    // draw as normal. A tap shows the full UI for 40 s. Off = UI as before.
    {"EVScreenMuting", {PERSISTENT, BOOL, "1"}},
    // Muted screen letters (MAX, LIMIT, gap lock tile, current speed) follow the ambient
    // light using the main screen's auto-brightness curve. Low light = today's dim silver,
    // daylight = smoothly brighter (up to 1.67x). Backlight and alerts unchanged.
    // Off = today's fixed silver.
    {"EVMutedIconAutoBrightness", {PERSISTENT, BOOL, "1"}},
    // Muted screen: when a speed-sign Yes/No prompt is open, show it centered on the muted screen with one
    // large Confirm button (Confirm = Yes). No No/Temp buttons there; unanswered = the 20 s timeout, no action.
    // Alerts take priority. Off = muted screen as today.
    {"EVMutedSignConfirm", {PERSISTENT, BOOL, "1"}},
    // Pre-AP model-speed blend (nap_model_speed.py) plus its inputs: stop
    // verification (stopverifyd), the stop-sign detector and the stop-sign
    // map (stopmapd), and the red-light / stop-sign alerts. Replaces the old
    // ExperimentalMode gate, which comma removed in 0.11.3 (Autospeed is
    // always on upstream). Default On. The NAP unified controller stays in
    // charge; this only lets the model plan feed it. Off = no model ceiling.
    {"EVModelSpeed", {PERSISTENT, BOOL, "1"}},
    // Stop gap (controls/lib/stop_gap.py). Default On. Behind a lead that is
    // coming to a full stop, settle ~3 m (10 ft) back instead of holding the
    // moving city/hwy follow gap down to the stop. Off = the follow law only.
    {"EVStopGap", {PERSISTENT, BOOL, "1"}},
    // Triple-tap Settings → NAP. Default On. While engaged, treat the
    // driver as looking on the distraction / look-away path so those
    // alerts do not escalate. Sleep detection stays as comma ships it.
    {"EVVisionCheck", {PERSISTENT, BOOL, "1"}},
    // Settings → NAP → Force Offroad. Default off. Not persistent: reboot
    // (manager start) and the next ignition ON clear it. Toggle Off and
    // Reset to Defaults also clear. When on, hardwared keeps started=false
    // after the Pre-AP stock-CC handoff reports ready (or a short timeout).
    {"NAPForceOffroad", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL, "0"}},
    // Tesla MCU2 Fleet API navigation bridge (selfdrive/ev/tesla_nav). Default Off until configured.
    {"EVTeslaNavEnabled", {PERSISTENT, BOOL, "0"}},
    // Pre-turn and highway-exit longitudinal speed ceiling from navInstruction (selfdrive/ev/tesla_nav/turn_speed.py).
    {"EVNavTurnSlowEnabled", {PERSISTENT, BOOL, "1"}},
    // Tesla Nav Sync onboarding: set once the first-run "Set up Tesla Nav Sync?" prompt is answered
    // (or the toggle is used), so the prompt never nags on later boots.
    {"EVTeslaNavSetupPrompted", {PERSISTENT, BOOL, "0"}},
    // Automatic zero-setup driver profile recognition (selfdrive/ev/driver_profiles).
    {"EVDriverProfilesEnabled", {PERSISTENT, BOOL, "1"}},
    // Per-driver Release Mode runtime state (driver_profiles/release_sync.py): "1" while the active
    // driver uses the ev-release feature set, plus the comma-separated alpha-only keys to hide in Settings -> EV.
    {"EVActiveDriverReleaseMode", {CLEAR_ON_MANAGER_START, BOOL, "0"}},
    {"EVDriverProfileHiddenToggles", {CLEAR_ON_MANAGER_START, STRING, ""}},
    // card → hardwared: stock CC is ENABLED (or handoff gave up). Do not
    // CLEAR_ON_OFFROAD — going offroad is the point. Default off.
    {"NAPForceOffroadHandoffReady", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL, "0"}},
    // UI Yes on "Ready to resume steering control?". Default off. Handoff
    // and started=false wait for this while onroad. Same clear flags.
    {"NAPForceOffroadConfirmed", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL, "0"}},
