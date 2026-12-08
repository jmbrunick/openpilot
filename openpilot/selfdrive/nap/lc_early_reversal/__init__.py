"""NAP lane-change early reversal (steering only, removable). Supersedes PR #435.

Problem (Dec 5 6:14:23 PM CT, route 0000004e seg 83 rlog; Dec 5 8:16:43 AM CT, route 00000048):
right after a tipped left change started, the driving model turned its planned curvature back
toward the original lane (6:14: -3.5e-4 -> +3.4e-4 1/m within 0.8 s, lane lines 0.97-0.99, no
radar lead in the lane). The car only got 0.2-0.4 m toward the line, but DesireHelper kept the
change "in progress" (blinker on, desire on) for 4-6 s until a line fade or the driver ended it.
Nothing in openpilot noticed that the model had refused the change.

Fix: while a target-locked change is starting, after at least MIN_LC_S (0.5 s), with lat active
and the car still under MAX_PROGRESS_M (0.5 m) toward the target, if the model's planned
curvature is turned away from the change by more than REVERSAL_K (1.5e-4 1/m, measured against
the road's curvature in the last BASE_WINDOW_S before the change) for REVERSAL_SUSTAIN_S (0.3 s),
the change is ended cleanly: state off, desire none, blinker hold released, and a short
"Lane change cancelled" alert (NOTICE_S). About RETRY_DELAY_S (1.5 s) later, if the turn
signal lamp is still on that side (stalk released, no hazards, >= 20 mph, lat on, no opposing
torque) the change is started once more with a fresh lock and a fresh desire pulse. A second
reversal ends it for good.

Replay of all 10 logged changes: both early reversals end at +0.95 s / +1.0 s after the lock;
every other change (6 successes, 2 fade stalls) is frame-identical. Longest reversal-like run in
a non-reversal change was 0.10 s (threshold 0.3 s).

Signs: openpilot desiredCurvature is POSITIVE = RIGHT, so a left change pulls it negative.
No steering command is added; the model's own path is what steers.

Param NAPLaneChangeEarlyReversal (BOOL, default On). Off = no reversal check.
"""
