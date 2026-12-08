"""NAP lane-change fade hold (steering only, removable). Supersedes PR #435.

Problem (Dec 5 6:30:40 PM CT, route 0000004e seg 100; Dec 8 6:45:54 AM CT, route 00000054 seg 63):
on a tipped left change the car had moved 1.1-1.2 m toward the new lane when the model's lane
lines faded (dashed paint at night / dawn, the car straddling the line). Line probability fell
under 0.4 and after LOW_CONFIDENCE_CANCEL_S (1.0 s) lane_change_target reported low confidence,
so DesireHelper cancelled the change ~0.6 m short of the line, desire went to none and the model
settled back. Justin finished each change by hand. Every lane change on those drives (successes
too) hit the same 1 s fade cancel; the successes only finished because the model kept going on
its own after the desire dropped.

Fix, only for a target-locked change that is clearly under way:

  * The car has moved at least HOLD_MIN_MOVE_M (1.0 m) toward the target since the lock,
  * lateral control has been active the whole time since the lock, and
  * the driver has never torqued against the change (OPPOSE_NM, same 0.55 Nm soft-yield floor)

then a line fade does not cancel the change. It is held until HOLD_CEILING_S (6.0 s) from the
start of the change; after that the original fade cancel applies again. While held, the crossing
line is followed through the fade by continuity using the model's faint line position (the
nearest line within LINE_MATCH_GATE_M, any probability), so crossing / finishing is still
geometry and a line that comes back is matched to the right line, never the next lane over.
The existing stall re-pulse (STALL_REPULSE_S, 3 s without progress) is unchanged and still
fires inside a hold.

Nothing else changes: emergency yank, opposite pull, opposite stalk, driver turn, slow-down and
the 12 s lock timeout still cancel exactly as before. No steering command is added.

Param NAPLaneChangeFadeHold (BOOL, default On). Off = the original 1 s fade cancel.
"""
