"""Shared NAP settings content.

Constants and user-facing text used by the NAP settings panels. Both UI trees
import from here so the safety-critical instruction strings (EPAS flash,
calibration, restore) have a single source.
"""
from openpilot.selfdrive.nap import speed_units

# Preset values for float/int params exposed as multiple-button selectors.
BRAKE_FACTOR_PRESETS = [0.5, 1.0, 1.5, 2.0]
PEDAL_CAN_BUS_VALUES = [0, 2]

MAP_SPEED_MODES = [0, 1, 2, 3]
MAP_SPEED_MODE_LABELS = ["Off", "Display", "Cap", "Follow"]
MAP_SPEED_OFFSETS_MPH = [-5, 0, 5]
MAP_SPEED_LOOKAHEAD = [0, 1, 2, 3]
MAP_SPEED_LOOKAHEAD_LABELS = ["Off", "Late", "Normal", "Early"]
MAP_SPEED_ACCEL = list(range(1, 11))
MAP_SPEED_ACCEL_LABELS = [str(i) for i in MAP_SPEED_ACCEL]
MAP_SPEED_ACCEL_DEFAULT = 5
MAP_SPEED_ACCEL_DESCRIPTION_MPH = (
  "MAX climb / open-road feel (1 lazy → 10 quicker). "
  + "Coming up behind a lead uses the same Accel 1–10 gradient "
  + "(including last-mph taper), not a hotter catch-up punch. "
  + "Brake to a lower MAX stays Accel 5. Lead still owns follow."
)
MAP_SPEED_ACCEL_DESCRIPTION_KPH = (
  "MAX climb / open-road feel (1 lazy → 10 quicker). "
  + "Coming up behind a lead uses the same Accel 1–10 gradient "
  + "(including last-km/h taper), not a hotter catch-up punch. "
  + "Brake to a lower MAX stays Accel 5. Lead still owns follow."
)
MAP_SPEED_ACCEL_DESCRIPTION = speed_units.units_text(MAP_SPEED_ACCEL_DESCRIPTION_MPH, MAP_SPEED_ACCEL_DESCRIPTION_KPH)
ADAPTIVE_ACCEL_DESCRIPTION = (
  "Softer accel near a lead so you don't overshoot. "
  + "Open road uses Acceleration 1–10. Coming up behind a lead uses that same Accel gradient, not a full-gap punch."
)
MAP_SPEED_MODE_DESCRIPTION = (
  "OSM posted limit for HUD MAX. Off: no change. Display: LIMIT sign only. "
  + "Cap: never exceed. Follow: track the limit. A stalk set "
  + "holds until the posted limit changes. Cap/Follow need the pedal."
)
MAP_SPEED_OFFSET_DESCRIPTION_MPH = (
  "Added to the OSM limit for Cap/Follow (mph)."
)
MAP_SPEED_OFFSET_DESCRIPTION_KPH = (
  "Added to the OSM limit for Cap/Follow (km/h)."
)
MAP_SPEED_OFFSET_DESCRIPTION = speed_units.units_text(MAP_SPEED_OFFSET_DESCRIPTION_MPH, MAP_SPEED_OFFSET_DESCRIPTION_KPH)
MAP_SPEED_LOOKAHEAD_DESCRIPTION = (
  "Ease MAX down for a lower limit ahead. Off: wait until GPS is on that way. "
  + "A stalk set holds; lookahead pauses while that set is active. "
  + "A higher limit far ahead never raises MAX. Radar lead still outranks map."
)
FOLLOW_DISTANCE_VALUES = list(range(1, 8))
FOLLOW_DISTANCE_LABELS = [str(i) for i in FOLLOW_DISTANCE_VALUES]
FOLLOW_DISTANCE_DEFAULT = 4
NAP_HYPERMILE = "EVHypermile"
NAP_HYPERMILE_STEP_DOWN = "EVHypermileStepDown"
NAP_HYPERMILE_HILL_CLIMB = "EVHypermileHillClimb"
NAP_FOLLOW_DISTANCE_CITY = "EVFollowDistanceCity"
NAP_FOLLOW_DISTANCE_HWY = "EVFollowDistanceHwy"
FOLLOW_DISTANCE_CITY_DESCRIPTION_MPH = (
  "City follow when MAX is under 50 mph. 1 closest, 7 farthest. Behind a "
  + "lead, the gap opens gradually to this (ego a bit slower than the lead), "
  + "then holds. Traveled speed is used only when MAX is unset. A stalk tip "
  + "steps this when MAX is under 50. Not Hypermile."
)
FOLLOW_DISTANCE_CITY_DESCRIPTION_KPH = (
  "City follow when MAX is under 80 km/h. 1 closest, 7 farthest. Behind a "
  + "lead, the gap opens gradually to this (ego a bit slower than the lead), "
  + "then holds. Traveled speed is used only when MAX is unset. A stalk tip "
  + "steps this when MAX is under 50. Not Hypermile."
)
FOLLOW_DISTANCE_CITY_DESCRIPTION = speed_units.units_text(FOLLOW_DISTANCE_CITY_DESCRIPTION_MPH, FOLLOW_DISTANCE_CITY_DESCRIPTION_KPH)
FOLLOW_DISTANCE_HWY_DESCRIPTION_MPH = (
  "Highway follow when MAX is 50 mph or higher. 1 closest, 7 farthest. "
  + "Behind a lead, the gap creeps toward this. Stays highway while slowing "
  + "under a highway MAX. A stalk tip steps this when MAX is 50 or higher, "
  + "including while still coming up to that MAX. Not Hypermile."
)
FOLLOW_DISTANCE_HWY_DESCRIPTION_KPH = (
  "Highway follow when MAX is 80 km/h or higher. 1 closest, 7 farthest. "
  + "Behind a lead, the gap creeps toward this. Stays highway while slowing "
  + "under a highway MAX. A stalk tip steps this when MAX is 50 or higher, "
  + "including while still coming up to that MAX. Not Hypermile."
)
FOLLOW_DISTANCE_HWY_DESCRIPTION = speed_units.units_text(FOLLOW_DISTANCE_HWY_DESCRIPTION_MPH, FOLLOW_DISTANCE_HWY_DESCRIPTION_KPH)
NAP_ONE_PEDAL_LONG = "EVOnePedalLong"
NAP_GAP_LOCK = "EVGapLock"
EV_COOP_BRAKING = "EVCoopBraking"
EV_UPHILL_ROLLBACK_HOLD = "EVUphillRollbackHold"
UPHILL_ROLLBACK_HOLD_DESCRIPTION = (
  "Alpha experiment, default Off. Pedal mode only. When stopped behind a "
  + "stationary car on an uphill slope and you lift off the brake, gently "
  + "applies a small, tightly capped forward pedal hold if the gap starts "
  + "growing from rollback. Never pulls forward past your stop gap, cuts "
  + "instantly on brake/gas/motion/lead pull-away, and fades out after 60 s."
)
COOP_BRAKING_DESCRIPTION = (
  "Default On. Pedal mode only. If openpilot is already slowing the car "
  + "(for traffic, a stop or a curve) and you press the brake, speed control "
  + "pauses and steering stays on. Let go of the brake and it picks back up at "
  + "your set speed, even from a stop. Braking hard, holding the brake a long "
  + "time while moving, or braking when the car was not slowing turns speed "
  + "control off as usual. Letting go while moving after a turn or exit leaves "
  + "steering only, with a chime. Stopped at a red light, letting go does not "
  + "pull away until the light turns green or you pull the stalk; stopped at a "
  + "stop sign, only a stalk pull goes. Off = the brake always pauses speed "
  + "control until a stalk SET."
)
GAP_LOCK_DESCRIPTION = (
  "Default On. Pedal mode. Hold the engage stalk toward you for 2 seconds "
  + "to keep the current radar gap in meters, even if long is paused. While "
  + "locked, bump the stalk up for 1 m closer or down for 1 m farther (8-80 m). "
  + "A full press, cancel, brake, or One-Pedal pause returns to Follow Distance. "
  + "Another 2 second hold stores a new distance."
)
ONE_PEDAL_LONG_DESCRIPTION = (
  "Default On. Pedal mode only. With OP long already on, pressing the "
  + "accelerator from rest pauses longitudinal — long lets go, lateral "
  + "stays, no full disable or take-control. That pause stays until a "
  + "stalk SET; lifting the pedal does not resume long. A light tip-in "
  + "pauses (slightly more sensitive than a full gasPressed). SET while your "
  + "foot is already on the pedal still arms long; lift starts it "
  + "(A+B / A3), same as today. After a from-rest pause, lift or "
  + "near-zero accel is Tesla regen through interceptor RELEASE. Off = "
  + "stock gas override + A+B/A3 resume. Brake that pauses long RELEASEs "
  + "immediately to stock Tesla regen."
)
HYPERMILE_DESCRIPTION = (
  "Default Off. Comfort-biased efficiency — early light ease, not max "
  + "regen. On snaps Adaptive Accel, Cap/Follow, Early lookahead, and "
  + "Accel 1; Off restores. Eco offset is posted-scaled so town 30 stays "
  + "30. Follow Distance stays the stock slider. Lead braking stays on."
)
FOLLOW_DISTANCE_DESCRIPTION_MPH = (
  "1 closest, 7 farthest. City when MAX is under 50 mph, highway at 50 "
  + "or higher (traveled speed only if MAX is unset). Behind a lead the "
  + "gap eases between them, not a step. A slower car ahead eases "
  + "off farther back (more distance, not a harder brake). Behind a lead, "
  + "a stalk tip steps the active 1–7; a full press still steps MAX. "
  + "No lead: both still adjust MAX."
)
FOLLOW_DISTANCE_DESCRIPTION_KPH = (
  "1 closest, 7 farthest. City when MAX is under 80 km/h, highway at 80 km/h "
  + "or higher (traveled speed only if MAX is unset). Behind a lead the "
  + "gap eases between them, not a step. A slower car ahead eases "
  + "off farther back (more distance, not a harder brake). Behind a lead, "
  + "a stalk tip steps the active 1–7; a full press still steps MAX. "
  + "No lead: both still adjust MAX."
)
FOLLOW_DISTANCE_DESCRIPTION = speed_units.units_text(FOLLOW_DISTANCE_DESCRIPTION_MPH, FOLLOW_DISTANCE_DESCRIPTION_KPH)
HYPERMILE_STEP_DOWN_DESCRIPTION_MPH = (
  "Default Off. Only while Hypermile is On. Larger posted-scale drop "
  + "(0 under 50 mph, −15 at 80). Maps-only; does not invent a drop."
)
HYPERMILE_STEP_DOWN_DESCRIPTION_KPH = (
  "Default Off. Only while Hypermile is On. Larger posted-scale drop "
  + "(0 under 80 km/h, −15 at 130). Maps-only; does not invent a drop."
)
HYPERMILE_STEP_DOWN_DESCRIPTION = speed_units.units_text(HYPERMILE_STEP_DOWN_DESCRIPTION_MPH, HYPERMILE_STEP_DOWN_DESCRIPTION_KPH)
HYPERMILE_HILL_CLIMB_DESCRIPTION = (
  "Default On. Only while Hypermile is On. IMU pitch holds grade on "
  + "Accel 1 climbs. Never raises MAX. Lead / MPC brake still wins."
)

NAP_SPEED_SIGN_LOG = "EVSpeedSignLog"
NAP_SIGN_OTHERS = "EVSignOthers"
NAP_TESLA_LIMIT_ENABLE = "EVTeslaLimitEnable"
NAP_TESLA_LIMIT_PRIMARY = "EVTeslaLimitPrimary"
NAP_SIGN_AUTO_CONFIRM = "EVSignAutoConfirm"
NAP_SPEED_SIGN_AUTO_CONFIRM = "EVSpeedSignAutoConfirm"
NAP_SPEED_SIGN_AUTO_CONFIRM_NIGHT = "EVSpeedSignAutoConfirmNight"
NAP_SPEED_SIGN_CONSTRUCTION_TEMP = "EVSpeedSignConstructionTemp"
NAP_SPEED_LIMIT_PREFER_OSM = "EVSpeedLimitPreferOsm"
NAP_SPEED_LIMIT_OSM_FALLBACK = "EVSpeedLimitOsmFallback"
EV_MAX_SPEED_UPDATES_MAP = "EVMaxSpeedUpdatesMap"
NAP_DRIVER_LAT_HANDOFF = "EVDriverLatHandoff"
EV_LAT_HANDOFF_MODE = "EVLatHandoffMode"  # 0 = Release, 1 = Blend
LAT_HANDOFF_MODE_DEFAULT = 1  # Blend
LAT_HANDOFF_MODE_LABELS = ["Release", "Blend"]
LAT_HANDOFF_MODE_DESCRIPTION = (
  "How Soft Lateral Handoff reacts when you push the wheel. Release: openpilot lets go of " +
  "steering while you steer, then takes it back. Blend: steering follows your push smoothly " +
  "and glides back to the lane the way you swerved. Only used while Soft Lateral Handoff is On."
)
NAP_LOW_VIS_BACKOFF = "EVLowVisBackoff"
NAP_CONE_LINE_HOLD = "EVConeLineHold"
NAP_CONE_LINE_LOG = "EVConeLineLog"
NAP_OBSTACLE_CHIME = "EVObstacleChime"
NAP_OBSTACLE_LOG = "EVObstacleLog"
NAP_STOPLIGHT_CHIME = "EVStoplightChime"
NAP_QUIET_CHIMES = "EVQuietChimes"
NAP_SCREEN_MUTING = "EVScreenMuting"
NAP_MODEL_SPEED = "EVModelSpeed"
NAP_VISION_CHECK = "EVVisionCheck"
NAP_FORCE_OFFROAD = "NAPForceOffroad"
DRIVER_LAT_HANDOFF_DESCRIPTION = (
  "Default On. A light purposeful push frees the wheel. Hands off "
  + "~0.15 s, then it blends back. Turn Off if rumble false-yields. "
  + "Off = stock lat."
)
LOW_VIS_BACKOFF_DESCRIPTION = (
  "Default On. Shows Low visibility when the model is unsure of the path, "
  + "or on sun glare (sun low ahead, or a bright drop while the path is also "
  + "unsure). Steering keeps following the path: a gentle limit, reduced only "
  + "as far as the model is unsure, never off. Over 45 s it alerts louder. "
  + "Longitudinal stays on. A repeated one-sided fight also stays yielded until "
  + "the model agrees with the wheel. Off = stock lateral, no Low visibility alert."
)
OBSTACLE_CHIME_DESCRIPTION = (
  "Default On. A short chime when the radar and the camera agree "
  + "something solid is in your lane or stepping into it, and when an "
  + "animal or a person is near the road. A still mailbox or post on "
  + "the shoulder stays quiet. It does not brake, steer, or turn "
  + "cruise off. Off stops the chime; the log still runs."
)
MODEL_SPEED_DESCRIPTION = (
  "Default On. Pre-AP only. The driving model's speed is blended into "
  + "the NAP planner so it can ease for red lights, stop signs and bends, "
  + "and the red-light / stop-sign check runs. Radar lead follow still "
  + "wins. Replaces comma's old Experimental Mode switch. "
  + "Off = radar and map speed only."
)
STOPLIGHT_CHIME_DESCRIPTION_MPH = (
  "Default On. While you are stopped in Drive (about 0 to 3 mph, including a little backward drift), the road camera watches "
  + "for the signal ahead. A red light shows a red flag on the screen; "
  + "when that red turns green you hear a ding, once per stop. Camera "
  + "only: it never brakes, steers, or changes engagement."
)
STOPLIGHT_CHIME_DESCRIPTION_KPH = (
  "Default On. While you are stopped in Drive (about 0 to 5 km/h, including a little backward drift), the road camera watches "
  + "for the signal ahead. A red light shows a red flag on the screen; "
  + "when that red turns green you hear a ding, once per stop. Camera "
  + "only: it never brakes, steers, or changes engagement."
)
STOPLIGHT_CHIME_DESCRIPTION = speed_units.units_text(STOPLIGHT_CHIME_DESCRIPTION_MPH, STOPLIGHT_CHIME_DESCRIPTION_KPH)
QUIET_CHIMES_DESCRIPTION = (
  "Default On. Turns everyday chimes and prompts way down, like Tesla's "
  + "Joe Mode — a quieter share of the usual volume, still adjusted for cabin "
  + "noise, and never so quiet you cannot hear them. Pick how quiet with the "
  + "presets below. Take Control "
  + "Immediately and collision warnings (Brake / Risk of Collision) stay "
  + "at full volume. Other alerts use the quiet volume. Off = normal volume."
)
NAP_QUIET_CHIMES_LEVEL = "EVQuietChimesLevel"
QUIET_CHIMES_LEVEL_LABELS = ["Ninja", "Whisper", "Polite", "Nag"]
QUIET_CHIMES_LEVEL_DEFAULT = 1  # Whisper
QUIET_CHIMES_LEVEL_DESCRIPTION = (
  "How loud everyday chimes and prompts are while Quiet Chimes is on: "
  + "Ninja 15%, Whisper 35% (default), Polite 55%, Nag 75% of the usual "
  + "volume. Even Ninja stays just barely audible. Take Control Immediately "
  + "and collision warnings (Brake / Risk of Collision) stay at 100%."
)
SCREEN_MUTING_DESCRIPTION = (
  "Default On. While you drive, the screen goes dark to cut cabin light "
  + "and distraction. Only the MAX speed and the speed limit stay up, small "
  + "and dim silver. Alerts (Take Control Immediately, collision, "
  + "soft-disable, driver monitoring) show exactly as normal. Tap the "
  + "screen to bring everything back for 40 seconds; each tap restarts the "
  + "40 seconds. Off = the screen works as before."
)
CONE_LINE_HOLD_DESCRIPTION = (
  "Default On. After you push the wheel away from a line of cones or "
  + "drums for about 1 second, openpilot keeps your line when it takes "
  + "the wheel back, instead of steering toward the cones. That offset "
  + "eases off once the line has been gone for a few seconds, or if you "
  + "steer back. Longitudinal stays on. A hard yank still cancels. "
  + "Off = the usual soft-handoff blend."
)
CONE_LINE_LOG_DESCRIPTION = (
  "Default On. Log-only radar cone-line detector (coneLineNAP in the "
  + "qlog). Does not steer by itself. Off stops the log; Hold my line "
  + "near cones then sees no line."
)
VISION_CHECK_DESCRIPTION = (
  "Default On. While engaged, after the look-at-road timer has counted "
  + "down about 1 s, treat you as looking so distracted and look-away "
  + "alerts do not escalate (no-face, uncertain, phone, pose, and eye "
  + "false nags). Holds until awareness recovers to full, not a one-frame "
  + "pulse. Fire time is random in the first 3 s of countdown (after 1 s, "
  + "then within the next 2 s). Sleep detection stays as comma ships it: "
  + "sleep warnings still fire. Hands-on ≥ 2, stalk cancel, door, and "
  + "reverse still hard-cancel. Always-on DM when not engaged is unchanged. "
  + "Turn Off for stock distracted-alert behavior."
)
FORCE_OFFROAD_DESCRIPTION = (
  "WARNING: Forces the device offroad and disengages openpilot even while " +
  "moving. On-road, a big Yes/No asks if you are ready to resume steering " +
  "control — No leaves assist as it was. Drive manually after Yes — no " +
  "steering or accel assist while this is on. Unlocks Download US Maps, " +
  "Refresh maps, software install, and other offroad-only NAP actions. " +
  "Default Off. Clears when you toggle Off, Reset to Defaults, reboot, or " +
  "the next time ignition turns on."
)
SIGN_OTHERS_DESCRIPTION = (
  "Default Off. Also classify stop, yield, do-not-enter, school, railroad and curve signs " +
  "on the Speed Sign Reader's crops. Display and log only: it never brakes, steers or changes speed. " +
  "Stop signs are only cross-checked against the driving model's own stop plan. " +
  "Needs an optional other_signs.onnx in /data/media/0/nap; without it this does nothing."
)

TESLA_LIMIT_DESCRIPTION = (
  "Default Off. Reads the instrument cluster's map speed limit from the Pre-AP chassis CAN "
  + "(base map limit 0x238, held 3 s at high confidence; the MPP value is shown in logs only and never confirms). "
  + "It is logged next to the OSM limit. On its own it never changes the speed limit openpilot uses; "
  + "Tesla Map Limit First does that and reads the same CAN messages without this toggle. "
  + "Also writes review notes to /data/media/0/nap/review_flags.jsonl where both maps change but no sign was read, "
  + "so those spots can be checked for a sign. No bookmarks, alerts or voice notes. Applies within 15 s."
)
SIGN_AUTO_CONFIRM_DESCRIPTION = (
  "Default Off. When a read sign matches the raw OSM limit or the Tesla base map limit "
  + "(read on a known road, heading matches, confidence at least 85 percent), it is saved as if you tapped Yes "
  + "and the Yes/No prompt clears. A read that matches neither map still asks you. "
  + "The Tesla match needs Tesla Map Limit or Tesla Map Limit First On."
)

SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION_MPH = (
  "Default On. When a speed sign is read with high confidence (at least 95 percent) on two matching reads, "
  + "it is saved as if you tapped Yes, with no map check. Reads between 85 and 95 percent confirm only when "
  + "the OSM and Tesla map limits are both known, equal, and within 5 mph of the sign. "
  + "Daytime only: at dusk, at night, or when daylight is unknown, you get the normal Yes/No prompt. "
  + "School signs never auto-confirm. Construction signs are never saved to the map. "
  + "Separate from the older Auto-Confirm Signs (exact map match) toggle."
)
SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION_KPH = (
  "Default On. When a speed sign is read with high confidence (at least 95 percent) on two matching reads, "
  + "it is saved as if you tapped Yes, with no map check. Reads between 85 and 95 percent confirm only when "
  + "the OSM and Tesla map limits are both known, equal, and within 5 km/h of the sign. "
  + "Daytime only: at dusk, at night, or when daylight is unknown, you get the normal Yes/No prompt. "
  + "School signs never auto-confirm. Construction signs are never saved to the map. "
  + "Separate from the older Auto-Confirm Signs (exact map match) toggle."
)
SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION = speed_units.units_text(SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION_MPH, SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION_KPH)
SPEED_SIGN_AUTO_CONFIRM_NIGHT_DESCRIPTION = (
  "Default Off. Only matters when Auto-Confirm Speed Signs is On. "
  + "Off: auto-confirm works in daylight only and goes back to the manual Yes/No prompt at night. "
  + "On: auto-confirm may also run at night and when daylight is unknown. "
  + "Every other check stays on (school signs, both maps agreeing, digit-reader agreement). "
  + "Keep this Off until night reads are validated: night reads are still wrong about 5 percent of the time."
)
SPEED_SIGN_CONSTRUCTION_TEMP_DESCRIPTION = (
  "Default Off. Orange construction speed signs are never saved to the map. "
  + "When On, a solid construction sign read (two matching reads, at least 85 percent) is used as a "
  + "temporary limit for this road on this drive only, and only when it is at or below the current limit, "
  + "so it can never raise your speed. Otherwise the normal Yes/No prompt stays."
)

TESLA_LIMIT_PRIMARY_DESCRIPTION = (
  "Default On. The car's own map speed limit (Pre-AP cluster base map, held 3 s at high confidence) "
  + "is the speed limit openpilot uses, ahead of OSM. Order: a sign you confirmed (Yes or auto-confirm) wins, "
  + "then a spot learned from the Tesla limit on earlier drives, then the live Tesla limit, then OSM. "
  + "Tesla wins over OSM whether it is higher or lower. "
  + "Short Tesla dropouts keep the last value for up to 6 s on the same road. "
  + "Where Tesla and OSM disagree on two separate drives, that stretch is remembered in "
  + "/data/media/0/nap/tesla_learned_limits.json so the next drive can slow early for it, and a review note is written. "
  + "Learned spots never count as a confirmed sign. The MPP value is never used. "
  + "Off: OSM and confirmed signs only. Applies within 15 s."
)

SPEED_LIMIT_PREFER_OSM_DESCRIPTION_MPH = (
  "Default Off. Speed limit source: Off uses the Tesla map limit ahead of OSM (Tesla Map Limit First). "
  + "On uses the OSM limit instead; the Tesla limit is still read and shown in the LIMIT popup but never used. "
  + "Confirmed signs and limits you set in the popup always win. Hold the onroad LIMIT plate 2 s for the popup: "
  + "tap the Tesla or OSM number to use it on this road, or set it with the 5 mph arrows and Save. "
  + "Saved limits apply from where you are on, both directions, never behind, until you tap Clear there. Applies within 15 s."
)
SPEED_LIMIT_PREFER_OSM_DESCRIPTION_KPH = (
  "Default Off. Speed limit source: Off uses the Tesla map limit ahead of OSM (Tesla Map Limit First). "
  + "On uses the OSM limit instead; the Tesla limit is still read and shown in the LIMIT popup but never used. "
  + "Confirmed signs and limits you set in the popup always win. Hold the onroad LIMIT plate 2 s for the popup: "
  + "tap the Tesla or OSM number to use it on this road, or set it with the 5 km/h arrows and Save. "
  + "Saved limits apply from where you are on, both directions, never behind, until you tap Clear there. Applies within 15 s."
)
SPEED_LIMIT_PREFER_OSM_DESCRIPTION = speed_units.units_text(SPEED_LIMIT_PREFER_OSM_DESCRIPTION_MPH, SPEED_LIMIT_PREFER_OSM_DESCRIPTION_KPH)
SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION_MPH = (
  "Default On. When the Tesla limit (live or learned) and the tagged OSM limit differ by more than 20 mph, "
  + "OSM is used (LIMIT shows OSM*) and the spot is added to the sign review list "
  + "(/data/media/0/nap/review_flags.jsonl). Road-type default (estimated) OSM limits never trigger it. "
  + "Confirmed signs and popup limits still win. Applies within 15 s."
)
SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION_KPH = (
  "Default On. When the Tesla limit (live or learned) and the tagged OSM limit differ by more than 30 km/h, "
  + "OSM is used (LIMIT shows OSM*) and the spot is added to the sign review list "
  + "(/data/media/0/nap/review_flags.jsonl). Road-type default (estimated) OSM limits never trigger it. "
  + "Confirmed signs and popup limits still win. Applies within 15 s."
)
SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION = speed_units.units_text(SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION_MPH, SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION_KPH)
MAX_SPEED_UPDATES_MAP_DESCRIPTION_MPH = (
  "Default On. On: changing MAX with the cruise stalk uses that speed right away (in Cap too). "
  + "Changing MAX never saves to the map by itself. If MAX no longer matches this road's speed limit "
  + "and you pull the cruise stalk toward you within 5 seconds while engaged, that speed is saved as "
  + "this road's speed limit in the map data from where you started adjusting, minus your speed limit "
  + "offset, rounded to 5 mph. After 5 seconds with no pull, or if you disengage, turn this Off, or the "
  + "road's limit changes, nothing is saved. Off: MAX changes never save to map data."
)
MAX_SPEED_UPDATES_MAP_DESCRIPTION_KPH = (
  "Default On. On: changing MAX with the cruise stalk uses that speed right away (in Cap too). "
  + "Changing MAX never saves to the map by itself. If MAX no longer matches this road's speed limit "
  + "and you pull the cruise stalk toward you within 5 seconds while engaged, that speed is saved as "
  + "this road's speed limit in the map data from where you started adjusting, minus your speed limit "
  + "offset, rounded to 5 km/h. After 5 seconds with no pull, or if you disengage, turn this Off, or the "
  + "road's limit changes, nothing is saved. Off: MAX changes never save to map data."
)
MAX_SPEED_UPDATES_MAP_DESCRIPTION = speed_units.units_text(MAX_SPEED_UPDATES_MAP_DESCRIPTION_MPH, MAX_SPEED_UPDATES_MAP_DESCRIPTION_KPH)

SPEED_SIGN_LOG_DESCRIPTION_MPH = (
  "Log-only MUTCD speed-sign detector on the ROAD camera + GPS. Default Off. " +
  "When On, speedsignd shows a SIGN plate with Yes/No (only Yes sets a local map speed limit) and may append a short " +
  "JSONL line under /data/media/0/nap/speed_signs.jsonl (t, lat, lon, bearing, mph, conf). " +
  "Detect keeps running while openpilot is engaged, at 1 Hz or slower so one " +
  "little core stays near 25 percent (idle at least 3× the inference). " +
  "Inference stays on CPU (never the GPU modeld uses). " +
  "SCHED_IDLE, or nice 19 if that is unavailable, one thread on core 2. " +
  "It backs off when the CPU is loaded or the driving model / controls report lag. " +
  "The plate shows the mph while engaged, not WAIT (WAIT was the old pause). " +
  "Manual driving — moving is OK — uses the same detect. Not gated on park or " +
  "Force Offroad. OSM upload is future work; this is JSONL + HUD only. " +
  "If you see TAKE CONTROL or driving-model lag, turn Logger Off and use " +
  "nap-release. Does not write sqlite, does not change cruise / HUD MAX, " +
  "and does not query osm.org. Stock modelV2 has no speedSign head. Real " +
  "roadside detection needs the compact YOLO ONNX on " +
  "/data/media/0/nap/speed_sign.onnx. If that file is missing, onroad SIGN " +
  "shows NO WT — use Install weights (Wi-Fi, offroad / Force Offroad), or: "
  + "python -m scripts.nap.install_speed_sign_weights. "
  + "That button also installs the CPU runtime into /data/media/0/nap/pylib. "
  + "If the weights are present and the runtime is not, the plate shows NO RT "
  + "and Settings says runtime missing — tap Install weights. "
  + "One read at 0.70 or higher on a real limit can light SIGN; a different "
  + "limit within 3 s clears it. Detect alternates a lower tile and an upper tile."
)
SPEED_SIGN_LOG_DESCRIPTION_KPH = (
  "Log-only MUTCD speed-sign detector on the ROAD camera + GPS. Default Off (always off while Use Metric System is on: it reads US mph signs). " +
  "When On, speedsignd shows a SIGN plate with Yes/No (only Yes sets a local map speed limit) and may append a short " +
  "JSONL line under /data/media/0/nap/speed_signs.jsonl (t, lat, lon, bearing, mph, conf). " +
  "Detect keeps running while openpilot is engaged, at 1 Hz or slower so one " +
  "little core stays near 25 percent (idle at least 3× the inference). " +
  "Inference stays on CPU (never the GPU modeld uses). " +
  "SCHED_IDLE, or nice 19 if that is unavailable, one thread on core 2. " +
  "It backs off when the CPU is loaded or the driving model / controls report lag. " +
  "The plate shows the speed while engaged, not WAIT (WAIT was the old pause). " +
  "Manual driving — moving is OK — uses the same detect. Not gated on park or " +
  "Force Offroad. OSM upload is future work; this is JSONL + HUD only. " +
  "If you see TAKE CONTROL or driving-model lag, turn Logger Off and use " +
  "nap-release. Does not write sqlite, does not change cruise / HUD MAX, " +
  "and does not query osm.org. Stock modelV2 has no speedSign head. Real " +
  "roadside detection needs the compact YOLO ONNX on " +
  "/data/media/0/nap/speed_sign.onnx. If that file is missing, onroad SIGN " +
  "shows NO WT — use Install weights (Wi-Fi, offroad / Force Offroad), or: "
  + "python -m scripts.nap.install_speed_sign_weights. "
  + "That button also installs the CPU runtime into /data/media/0/nap/pylib. "
  + "If the weights are present and the runtime is not, the plate shows NO RT "
  + "and Settings says runtime missing — tap Install weights. "
  + "One read at 0.70 or higher on a real limit can light SIGN; a different "
  + "limit within 3 s clears it. Detect alternates a lower tile and an upper tile."
)
SPEED_SIGN_LOG_DESCRIPTION = speed_units.units_text(SPEED_SIGN_LOG_DESCRIPTION_MPH, SPEED_SIGN_LOG_DESCRIPTION_KPH)

INSTALL_SPEED_SIGN_WEIGHTS_INSTRUCTIONS = """\
Install speed-sign ONNX weights and the CPU runtime

Downloads the published YOLOv8n ONNX (~12 MB) from GitHub Release
speed-sign-onnx-v8 (v4.1, v3, then v2, fallback) / speed_sign.onnx and writes
/data/media/0/nap/speed_sign.onnx (SHA-256 and size checked). Replaces an
older file at that path, including an already-installed v3. Settings →
Speed Sign Weights shows Out of date when the sha does not match — tap
Install weights again. Do not keep the v1 file.

The same tap downloads pinned onnxruntime 1.31.0 (CPU, cp312, aarch64,
SHA-256 checked) and unzips it into /data/media/0/nap/pylib. It does not
pip-install and does not modify the system venv. speedsignd loads that
directory via sys.path only when the image has no onnxruntime. Until
that import works, Settings says runtime missing — tap Install weights and the onroad plate
shows NO RT.

Without the ONNX, Speed Sign Logger On still starts speedsignd, but the
onroad SIGN plate shows NO WT and will not read real roadside signs.

PRECONDITIONS:
  1. Device is offroad / parked (Force Offroad if you are in the car)
  2. Wi-Fi that can reach GitHub Releases and files.pythonhosted.org
  3. ~40 MiB free on /data

Takes a couple of minutes. speedsignd retries the ONNX onroad without a
reboot. Install warms the reader once here (offroad), and speedsignd
warms it once at startup while disengaged. onnxruntime has no compile
step, so a new weights file does not wait on compile-wait, and the
reader cannot stay gated for a whole drive (a timeout opens the gate
and logs a warning). Tinygrad CLANG, only if onnxruntime is missing,
still prefers that disengaged warmup. The session is cached per weights
sha under /data. A clear MUTCD R2-1 needs two agreeing reads. Inference
stays on CPU: the vendored onnxruntime, never the GPU. The stock 3X
image has neither onnxruntime nor cv2.dnn.

Does not write sqlite, does not change cruise / HUD MAX, and does not
query osm.org.

Press START to download."""

# Forwarded 0x45 STW_ACTN_RQ wiper / high-beam. Persist 0=Off, 3=Auto
# so flashed cars / logs stay compatible. Legacy Int(1)/On(2) coerce to Off.
WIPER_SPEED_OFF = 0
WIPER_SPEED_AUTO = 3
WIPER_SPEED_VALUES = [WIPER_SPEED_OFF, WIPER_SPEED_AUTO]
WIPER_SPEED_LABELS = ["Off", "Auto"]
WIPER_HUD_OFF = "Wipers Off"
WIPER_HUD_AUTO = "Wipers Auto"
WIPER_HUD_DURATION_S = 2.5
WIPER_SENSITIVITY_VALUES = [0, 1, 2, 3, 4]
WIPER_SENSITIVITY_LABELS = ["Drier", "Dry", "Mid", "Wet", "Wetter"]
WIPER_SENSITIVITY_DEFAULT = 2
HIGH_LOW_BEAM_VALUES = [0, 1, 2]
HIGH_LOW_BEAM_LABELS = ["Off", "Low", "High"]
WIPER_SPEED_DESCRIPTION = (
  "NAP wipers: Off or Auto. Off leaves the driver's real stalk collar " +
  "alone. Auto overlays WprSw6Posn INTERVAL1 (collar=1) and " +
  "WprWashSw_Psd=0 only when the car is on, gear is Drive or Reverse, " +
  "speed is above a small creep floor, and the 3X road camera sees a " +
  "rainy or icy/frosted windshield. Hold INTERVAL1 at ~100 Hz (same " +
  "last-win as high-beam) so live stalk Off (collar=0) cannot cancel. " +
  "While Auto is selected and dry (or Park/Neutral/standstill), still " +
  "extra-forward 0x45 rest with collar forced 0 so Pre-AP drops " +
  "intermittent; a wipe 1→0 sends rest immediately. Park, Neutral, and " +
  "standstill (v≈0) never Auto-wipe. Default Off — Auto is opt-in, not " +
  "every drive. Double-flick the wiper collar Off→Int1→Off within 1 s " +
  "to toggle Auto on or off; the stock stalk stays Off. Sensitivity " +
  "(Drier→Wetter) sets Auto aggressiveness. DAS wiper fields stay 0 " +
  "(they were ignored and caused a controls mismatch). Do not engage NAP " +
  "and do not pull the stalk. No spray. No auto headlights."
)
WIPER_SENSITIVITY_DESCRIPTION = (
  "Auto only. More dry (Drier) ↔ more wet (Wetter). Mid is the baseline. " +
  "Lower wipes sooner / more often; higher tolerates more film before a " +
  "repeat wipe. Scales the first-wipe bar, the post-wipe repeat bar, and " +
  "the light-mist minimum rewipe gap (Drier ~5–8 s, Dry ~8–12 s, Mid " +
  "~20–25 s). Below acquire, Drier/Dry still fire an occasional thin-mist " +
  "INTERVAL1 (~18/22 s). Does not spray."
)
HIGH_LOW_BEAM_DESCRIPTION = (
  "Pre-AP Model S only, for on-car testing. Default Off. Low is the same as " +
  "Off — the stalk's rest 0x45 (00ff00) is low/cancel, so there is no extra " +
  "nibble to hold. The real stalk continuously sends 00ff04 while high " +
  "beams are held, not a one-shot press. High matches that: keep sending " +
  "00ff04 (nibble 4 held) on the live 0x45, same counter, until you turn " +
  "the setting off, so bus 0 IDLE cannot last-win as a cancel. Off/Low " +
  "returns the real stalk. Off/Low then High is not a one-shot tap. The " +
  "extra-forward is the same 0x45, not a second 0x45. No spray. DAS " +
  "wiper/beam fields stay 0. Car on is enough. Do not send FLASH. No auto " +
  "headlights."
)

# Radar lateral offset bounds (meters). Added to radar yRel in
# radar_interface.py. Negative = shift toward left; positive = toward right.
# ~0.27 is typical for the 3D-printed factory-location mount.
RADAR_OFFSET_MIN = -2.0
RADAR_OFFSET_MAX = 2.0


CALIBRATE_PEDAL_INSTRUCTIONS = """\
NAP Pedal Calibrator

This script calibrates the comma pedal interceptor for your pre-AP Tesla Model S.

PRECONDITIONS:
  1. Car must be ON
  2. Gear must be in NEUTRAL
  3. Brake pedal must be PRESSED and held
  4. Do NOT press the accelerator pedal during calibration

The calibration process will:
  - Detect pedal zero position
  - Detect pedal maximum position
  - Fine-tune the scale factor
  - Validate the calibration values
  - Save calibration to params

Press START when ready to begin calibration."""


CALIBRATE_RADAR_INSTRUCTIONS = """\
NAP Radar Calibrator

This script displays filtered radar points to help align the Bosch radar.

PRECONDITIONS:
  1. Vehicle must be safely parked
  2. Radar must be properly mounted and connected
  3. Place a calibration target 3-10m ahead, centered on the vehicle axis

The calibration display will show:
  - Radar points within 2.5-14.5m ahead
  - Lateral offset from center
  - Adjust radar aim until target shows ~0.0m lateral

Press START when ready to begin."""


TEST_RADAR_INSTRUCTIONS = """\
NAP Radar Test

This script displays live radar data for testing and verification.

The test will show:
  - All detected radar points
  - Distance and relative velocity
  - Track status and confidence

This is useful for:
  - Verifying radar installation
  - Checking radar alignment
  - Debugging radar issues

Press START to begin the radar test."""


FLASH_EPAS_INSTRUCTIONS = """\
EPAS Firmware Flash

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will modify your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the flash if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the flash will brick the EPAS module

RISKS:
  - Incorrect firmware can disable power steering
  - Interrupted flash can brick the EPAS module
  - This modification may void warranties

Only proceed if you:
  - Fully understand the implications
  - Have backup EPAS firmware available
  - Are comfortable with the risks involved

Press START only if you accept these risks."""


BACKUP_EPAS_INSTRUCTIONS = """\
EPAS Firmware Backup

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on. If the car
   is not on, the script will time out.)

This action only reads the stock EPAS firmware and saves it.
No flashing or firmware modifications are performed.

Run this before any Flash operation so you have a local backup.

PRECONDITIONS:
  - Stable 12V power
  - Do not power-cycle during extraction

Press START to extract the EPAS firmware backup."""


RESTORE_EPAS_INSTRUCTIONS = """\
EPAS Firmware Restore

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will reflash your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the restore if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the restore will brick the EPAS module

This operation:
  - Uses the extracted stock EPAS firmware image
  - May take several minutes to complete
  - Should NOT be interrupted once started

RISKS:
  - Interrupted flash can brick the EPAS module
  - Incorrect image can disable power steering

Only proceed if you:
  - Need to return to stock EPAS firmware
  - Understand and accept the risks

Press START only if you accept these risks."""


DOWNLOAD_US_MAPS_INSTRUCTIONS = """\
Download US OSM speed-limit maps

Fetches a prebuilt sqlite of OpenStreetMap maxspeed ways for the United States
and installs it at /data/media/0/osm/speed_limits.sqlite.

This is the first-install of the full published US pack (not Overpass).
Not stored in git (too large). After flash, run this once over Wi-Fi.

PRECONDITIONS:
  1. Device is offroad / parked
  2. Wi-Fi that can reach GitHub Releases
  3. 850 MiB free on /data (same filesystem as /data/media/0/osm/)
     ~200 MiB zst + ~541 MiB sqlite + 80 MiB margin. Stages in
     /data/media/0/osm/.download/ — not /tmp.

If a previous download died with ENOSPC / "No space left on device":
  rm -f /data/media/0/osm/*.partial /data/media/0/osm/.download/*
  then clear old routes/videos if df -h /data is still short.

Takes a few minutes. mapd reloads onroad within ~15 seconds — no reboot.

For later local updates use Refresh maps (live OSM within 100 miles).

Data is (c) OpenStreetMap contributors (ODbL).
https://www.openstreetmap.org/copyright

Press START to download."""


REFRESH_MAPS_INSTRUCTIONS = """\
Query live OSM within 100 miles and merge into the US pack

Queries live OpenStreetMap speed limits within 100 miles (~160.9 km) of
this car and merges them into the installed US maps. Ways in that radius
are replaced; the rest of the US pack is kept. Tagged OSM maxspeed wins.
In Minnesota, unmarked roads also get statutory estimates (not uploaded
to OSM) so Refresh maps does not wipe those pack fills.

Uses a GNSS fix if one arrives (waits up to 10s), otherwise last stored GPS.
Will not guess a city. If maps are not installed yet, downloads the US pack
first and then overlays the 100-mile extract -- never a 100-mile-only file.

PRECONDITIONS:
  1. Device is offroad / parked
  2. Wi-Fi that can reach Overpass (overpass-api.de)
  3. GPS: wait for a satellite fix, or start openpilot onroad until the GPS
     icon/fix is up for about a minute, then retry
  4. Stages the merge on /data/media/0/osm/.download/ -- not /tmp.
     A previous good sqlite is kept if OSM times out or the merge fails.

Overpass can take several minutes. mapd reloads onroad within ~15s --
no reboot.

Data is (c) OpenStreetMap contributors (ODbL).
https://www.openstreetmap.org/copyright

Press START to refresh."""


ACKNOWLEDGMENTS_INTRO = "Special thanks to the following members. This project wouldn't be possible without you:"

ACKNOWLEDGMENTS_NAMES = [
  "Boggyver and the Tinkla Project",
  "Lukas Loetkolben",
  "Johnmr1",
  "SeriouslySerious",
  "Pod042",
  "1FrostlySlime",
]


def acknowledgments_html() -> str:
  """Render the acknowledgments block as HTML for HtmlRenderer."""
  names_html = "<br>".join(f"<b>{n}</b>" for n in ACKNOWLEDGMENTS_NAMES)
  return f"<p>{ACKNOWLEDGMENTS_INTRO}</p><p>{names_html}</p>"


def acknowledgments_text() -> str:
  """Render the acknowledgments block as plain text."""
  bullets = "\n".join(f"  {n}" for n in ACKNOWLEDGMENTS_NAMES)
  return f"{ACKNOWLEDGMENTS_INTRO}\n\n{bullets}"


def find_preset_index(presets: list, value, default: int = 0) -> int:
  """Find the closest matching preset index for a given value."""
  try:
    return presets.index(value)
  except ValueError:
    return min(range(len(presets)), key=lambda i: abs(presets[i] - value))


def normalize_wiper_speed(setting) -> int:
  """UI/runtime Off or Auto. Legacy Int(1)/On(2) and unknowns are Off."""
  try:
    if int(setting) == WIPER_SPEED_AUTO:
      return WIPER_SPEED_AUTO
  except (TypeError, ValueError):
    pass
  return WIPER_SPEED_OFF


def wiper_speed_button_index(setting) -> int:
  """Index into WIPER_SPEED_VALUES / LABELS (Off=0, Auto=1)."""
  return 1 if normalize_wiper_speed(setting) == WIPER_SPEED_AUTO else 0


def wiper_hud_text(setting) -> str:
  return WIPER_HUD_AUTO if normalize_wiper_speed(setting) == WIPER_SPEED_AUTO else WIPER_HUD_OFF


def apply_nap_factory_defaults(params) -> None:
  """Reset the Endless Voyage driving and UI settings to their defaults.

  Car hardware setup and calibration (pedal, radar, iBooster / brake) is kept
  exactly as it is; only the comma device reset clears those. Force Pre-AP
  stays on. Both the 3X and comma four Reset buttons call this, and it updates
  /data/media/0/ev/settings_backup.json so an intentional reset is never
  undone on the next boot (the preserved hardware values are saved as-is).
  """
  from opendbc.car.tesla.preap.nap_params import NAPParamKeys, DEFAULTS
  from openpilot.selfdrive.ev.settings_backup.backup import (
    SHARED_HARDWARE_NAP_KEYS,
    _BlockingWrites,
    reset_ev_settings_backup,
    sync_ev_one_pedal_mirror,
  )

  # Shared car-hardware / calibration keys are never reset here.
  hardware_keys = set(SHARED_HARDWARE_NAP_KEYS)

  # Blocking writes so the backup snapshot at the end sees the reset values
  # (Params writes are asynchronous by default).
  params = _BlockingWrites(params)

  for key, default in DEFAULTS.items():
    if key in hardware_keys:
      continue
    if key in (
      NAPParamKeys.ADAPTIVE_ACCEL,
      NAPParamKeys.ONE_PEDAL_LONG,
      NAPParamKeys.FOLLOW_DISTANCE_CITY,
      NAPParamKeys.FOLLOW_DISTANCE_HWY,
      NAPParamKeys.FOLLOW_DISTANCE_SPLIT_MIGRATED,
    ):
      continue
    if isinstance(default, bool):
      params.put_bool(key, default)
    elif isinstance(default, (int, float)):
      params.put(key, default)

  # Locked-in Endless Voyage defaults
  params.put("EVMapSpeedMode", 3)  # Follow
  params.put("EVMapSpeedOffsetMph", 0)
  params.put("EVMapSpeedLookahead", 2)  # Normal
  params.put("EVMapSpeedAccel", MAP_SPEED_ACCEL_DEFAULT)  # 5
  params.put_bool("EVAdaptiveAccel", True)
  params.put("EVFollowDistanceCity", FOLLOW_DISTANCE_DEFAULT)  # 4
  params.put("EVFollowDistanceHwy", FOLLOW_DISTANCE_DEFAULT)  # 4
  params.put("LongitudinalPersonality", 1)  # Standard
  params.remove("EVMapSpeedDbPath")
  params.put_bool(NAP_SPEED_SIGN_LOG, True)  # Speed Sign Reader: On
  params.put_bool(NAP_SPEED_SIGN_AUTO_CONFIRM, True)  # Daytime auto-confirm: On
  params.put_bool(NAP_SPEED_SIGN_AUTO_CONFIRM_NIGHT, False)  # Night auto-confirm: Off
  params.put_bool(NAP_SPEED_SIGN_CONSTRUCTION_TEMP, False)
  params.put_bool("EVSignDigitReader", False)
  params.put_bool(NAP_TESLA_LIMIT_ENABLE, False)
  params.put_bool(NAP_TESLA_LIMIT_PRIMARY, True)
  params.put_bool(NAP_SPEED_LIMIT_PREFER_OSM, False)
  params.put_bool(NAP_SPEED_LIMIT_OSM_FALLBACK, True)
  params.put_bool(EV_MAX_SPEED_UPDATES_MAP, True)  # Max Speed Updates Map Limit: On
  params.put_bool(NAP_SIGN_AUTO_CONFIRM, False)
  params.put_bool(NAP_SIGN_OTHERS, False)
  params.put_bool(NAP_DRIVER_LAT_HANDOFF, True)
  params.put(EV_LAT_HANDOFF_MODE, LAT_HANDOFF_MODE_DEFAULT)  # Blend
  params.put_bool(NAP_LOW_VIS_BACKOFF, True)
  params.put_bool(NAP_CONE_LINE_HOLD, True)
  params.put_bool(NAP_CONE_LINE_LOG, True)
  params.put("EVConeAvoid", 1)  # Log-only
  params.put_bool(NAP_OBSTACLE_CHIME, True)
  params.put_bool(NAP_OBSTACLE_LOG, True)
  params.put_bool(NAP_STOPLIGHT_CHIME, True)
  params.put_bool(NAP_QUIET_CHIMES, True)
  params.put(NAP_QUIET_CHIMES_LEVEL, QUIET_CHIMES_LEVEL_DEFAULT)  # Whisper 35%
  params.put_bool(NAP_SCREEN_MUTING, True)
  params.put_bool(NAP_MODEL_SPEED, True)
  params.put_bool(NAP_VISION_CHECK, True)
  params.put_bool(NAP_HYPERMILE, False)
  params.put_bool(NAP_HYPERMILE_STEP_DOWN, False)
  params.put_bool(NAP_HYPERMILE_HILL_CLIMB, True)
  params.put_bool(NAP_ONE_PEDAL_LONG, True)
  params.put_bool(NAP_GAP_LOCK, True)
  params.put_bool(EV_COOP_BRAKING, True)
  params.put_bool(EV_UPHILL_ROLLBACK_HOLD, False)
  params.remove("EVHypermileSaved")
  params.put_bool(NAP_FORCE_OFFROAD, False)
  params.put_bool("NAPForceOffroadConfirmed", False)
  params.put_bool("NAPForceOffroadHandoffReady", False)
  # Force Pre-AP is locked on in the panel; keep it on across reset.
  params.put_bool(NAPParamKeys.FORCE_PRE_AP, True)
  sync_ev_one_pedal_mirror(params)
  reset_ev_settings_backup(params)

def coerce_wiper_speed_param(params) -> int:
  """Read EVWiperSpeed, treat Int/On as Off, and persist the coercion."""
  try:
    raw = params.get("EVWiperSpeed", return_default=True)
    setting = 0 if raw is None or raw == "" else int(raw)
  except (TypeError, ValueError, AttributeError):
    setting = 0
  norm = normalize_wiper_speed(setting)
  if norm != setting:
    try:
      params.put("EVWiperSpeed", norm)
    except Exception:
      pass
  return norm
