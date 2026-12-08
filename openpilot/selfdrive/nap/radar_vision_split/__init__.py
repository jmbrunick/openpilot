"""NAP radar/vision split release (longitudinal lead selection, removable).

Problem (Dec 8 11:58 AM CT, route 00000057--b9413b7d8f seg 20): a "Risk of collision" warning (FCW) while
accelerating from 8 to 24 mph through a green-light intersection. A stationary radar return dead ahead (track 960,
~40 m, a signal mast arm or sign gantry over the lane: absolute speed ~0.4 m/s) was taken as leadOne
at 1294.5 s, the moment the camera's lead probability crossed 0.5, because the camera's lead
(a real car 45 m ahead doing ~10 m/s, speed sigma ~4 m/s) fell inside the 3-sigma speed gate. The
radar-prefer incumbent hold then kept track 960 as the lead for the next 4 s while the camera lead
pulled away (45 -> 69 m, 10 -> 17 m/s) and the track closed from 38 m to 6 m. The planner saw a
stopped lead closing at 10 m/s, braked at -3.5 m/s^2 and raised FCW (gas was pressed throughout).
Stock fusion (prefer off) drops the track 0.3 s after acquisition; the incumbent hold is what kept it.

Fix: while radar prefer holds a *stationary* track as leadOne, if a confident camera lead (prob >= 0.7,
near our path) is MIN_GAP_M or more beyond it and is moving at least MIN_SPEED_DIFF_MS faster than the
track, for PERSIST_S, the track is released and kept out of association until that disagreement has
been gone for CLEAR_S (or the track disappears). The lead then comes from the camera / the other
radar track exactly as stock fusion would pick it.

What still holds: a stopped car in our lane that the camera also sees (camera lead within MIN_GAP_M of
the track, or camera lead not moving faster), any track while camera confidence is low (rain, spray),
every moving track, and the standstill / <4 m/s low-speed stop (it reads the unfiltered track list).

Param NAPRadarVisionSplit (BOOL, default On). Off = previous behaviour.
"""
