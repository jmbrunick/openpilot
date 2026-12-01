"""nap-release build switches.

nap-release is the drivable backup: only features that were road-tested on
nap-dev. These flags turn off what is not, without deleting code, so the
cereal schema, params, and shared helpers (pathobstacled uses speedsignd.nv12)
stay identical to nap-dev.
"""
NAP_RELEASE = True

# Speed sign reader: speedsignd is not started, its toggles and the SIGN
# plate are hidden. Code, params and the liveSpeedSignNAP struct stay.
SPEED_SIGN_ENABLED = not NAP_RELEASE

# Roundabout Steering Assist (ring curvature blend, NAPRoundaboutAssist):
# forced off and its toggle hidden. Roundabout yield (#290) and MAX restore
# on exit (#289) are part of the tested steering/long stack and stay.
ROUNDABOUT_ASSIST_ENABLED = not NAP_RELEASE

# Log-only outputs that change nothing the driver sees: cone-line wouldSteer
# (published as 0.0). The cone line itself stays because Hold my line uses it.
LOG_ONLY_EXTRAS = not NAP_RELEASE

# Curve follow (NAPCurveFollow): forced off on release, whatever the param says.
# It is untuned for active use (see curve_follow_eval). CurveMaxHold in card
# keeps handling bends exactly as before (it only steps aside in active mode).
CURVE_FOLLOW_ENABLED = not NAP_RELEASE

# Newer roundabout work (Dec 1: not on release until Justin says). Release keeps
# what it had before the Dec 1 sync: roundabout yield (#290), MAX restore when
# the ring hint clears (#289) and the map ring speed ease at the fixed 140 m
# onset. Each flag turns one piece off in code, with the old behavior in place.
#  #346 trunk-road ring detection: motorway AND trunk rings stay suppressed.
TRUNK_RING_ENABLED = not NAP_RELEASE
#  #347 stop braking once the car is leaving the ring (RingExitHold, leaving_ring).
RING_EXIT_HOLD_ENABLED = not NAP_RELEASE
#  #314 speed-based slow-down start + #323's retune of it: fixed 140 m onset, flat
#  ring target, -2.0 decel floor, no jerk limit, old exit-restore target.
RING_SPEED_ONSET_ENABLED = not NAP_RELEASE
#  #323 roundabout parts: right-blinker exit gate, 1.75 mph/s restore rate, and the
#  ring-latched flag that blocks ALC tips on the ring. Release restores MAX only
#  once the ring hint clears (#289).
RING_EXIT_GATE_ENABLED = not NAP_RELEASE
#  #307 roundabout map pack parts: synthetic mini-roundabout rings are ignored and
#  ring advisory speeds are not merged on Refresh maps. (The v5 pack itself still
#  carries them; see RELEASES.md.)
RING_MAP_V4_ENABLED = not NAP_RELEASE

