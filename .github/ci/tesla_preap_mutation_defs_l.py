"""Gap Lock authority mutation definitions (Dec 8 curve brake while locked).

Dec 8 06:3x CST (ev6pm segs 81-82): locked at 16 m behind a radar lead that
was pulling away, the curve-follow ceiling braked the car to -1.37 m/s² in
a bend. With NAPGapLockAuthority (default On) a solid locked target owns
longitudinal; a lost target holds current speed for 4 s. Each entry reverts
one piece and must fail the pinned tests with an AssertionError.
"""
from tesla_preap_mutation_common import HistoricalMutation

T = "openpilot/selfdrive/controls/tests/test_gap_lock_authority.py"
CF = "openpilot/selfdrive/controls/tests/test_curve_follow_planner.py"
GLA = "openpilot/selfdrive/controls/lib/gap_lock_authority.py"
GL = "openpilot/selfdrive/controls/lib/gap_lock.py"
LP = "openpilot/selfdrive/controls/lib/longitudinal_planner.py"
UL = "openpilot/selfdrive/controls/lib/unified_lead.py"

_OWN_CURVE = f"{CF}::test_gap_lock_through_a_curve_owns_the_command"
_OWN_BRAKE = f"{CF}::test_gap_lock_braking_in_a_curve_is_not_delayed_or_softened"
_OWN_EXIT = f"{CF}::test_gap_lock_exit_reaccel_follows_the_lock_not_the_curve"
_OWN_FROM_LOCK = f"{CF}::test_gap_lock_lead_braking_mid_curve_builds_from_the_lock_command"
_OFF_CURVE = f"{CF}::test_gap_lock_authority_off_keeps_the_curve_ceiling"
_DEFAULT = f"{T}::test_param_is_on_by_default_and_only_an_explicit_zero_turns_it_off"
_MODE = f"{T}::test_mode_needs_the_locked_radar_track"
_HOLD = f"{T}::test_target_lost_holds_current_speed_for_four_seconds_then_clears"
_HOLD_FAST = f"{T}::test_a_new_faster_lead_during_the_hold_cannot_pull_the_car_forward"
_HOLD_FN = f"{T}::test_hold_command_never_accelerates"
_RESUME = f"{T}::test_target_returns_inside_the_window_and_the_lock_resumes"
_OFF_2S = f"{T}::test_authority_off_keeps_the_two_second_clear"
_CUTIN = f"{T}::test_a_closer_cut_in_is_not_owned_and_still_brakes"
_FCW = f"{T}::test_fcw_takes_the_deeper_lead_free_command"
_MODEL = f"{T}::test_locked_law_ignores_the_model_path_and_model_quality"
_PULL = f"{T}::test_pulling_away_branch_does_not_apply_max_while_owned"
_BLEND = f"{T}::test_locked_controller_skips_the_model_confidence_blend"
_TURN = f"{T}::test_lock_accelerates_in_a_turn_like_on_a_straight"


def _m(name, path, original, replacement, *tests):
  return HistoricalMutation(name=name, source_path=path, original=original, replacement=replacement,
                            test_nodes=tuple(tests))


MUTATIONS_L = (
  _m("gap-authority-default-off", GLA,
     b"    return params.get_bool(PARAM_KEY) is not False\n",
     b"    return params.get_bool(PARAM_KEY) is True\n",
     _DEFAULT),
  _m("gap-authority-curve-ceiling-back", LP,
     b"    if auth.active:\n      a_curve = None\n",
     b"    if auth.active:\n      pass\n",
     _OWN_CURVE, _OWN_BRAKE, _OWN_EXIT, _OWN_FROM_LOCK),
  _m("gap-authority-turn-accel-cap-back", LP,
     b"    if self._turn_a_max is not None and not auth.active:\n",
     b"    if self._turn_a_max is not None:\n",
     _TURN),
  _m("gap-authority-seed-from-lead-free", LP,
     b"    if auth.active and self._gap_auth_last is not None:\n      seed_base = float(self._gap_auth_last)\n",
     b"    if False:\n      seed_base = float(self._gap_auth_last)\n",
     _RESUME, _OWN_FROM_LOCK),
  _m("gap-authority-off-switch-ignored", LP,
     b"    auth = self._gap_auth.update(enabled=self._gap_auth_enabled,",
     b"    auth = self._gap_auth.update(enabled=True,",
     _OFF_CURVE, _OFF_2S),
  _m("gap-authority-absent-back-to-2s", GLA,
     b"AUTHORITY_ABSENT_S = 4.0\n",
     b"AUTHORITY_ABSENT_S = 2.0\n",
     _HOLD, _MODE),
  _m("gap-authority-latch-ignores-absent-window", GL,
     b"    if self._absent >= float(self.absent_s):\n",
     b"    if self._absent >= GAP_LOCK_ABSENT_S:\n",
     _HOLD, _RESUME),
  _m("gap-authority-hold-removed", LP,
     b"    if auth.holding:\n      # Target lost: hold current speed.",
     b"    if False:\n      # Target lost: hold current speed.",
     _HOLD, _HOLD_FAST),
  _m("gap-authority-hold-allows-accel", GLA,
     b"  return min(0.0, float(lead_command))\n",
     b"  return float(lead_command)\n",
     _HOLD_FN, _HOLD_FAST),
  _m("gap-authority-owns-any-radar-lead", GLA,
     b"    return lead.radar is True and int(lead.radarTrackId) == int(track_id)\n",
     b"    return lead.radar is True\n",
     _MODE, _CUTIN),
  _m("gap-authority-fcw-min-removed", LP,
     b"    if self.fcw or self.output_should_stop or force_decel:\n      command = min(command, existing)\n",
     b"    if False:\n      command = min(command, existing)\n",
     _FCW),
  _m("gap-authority-model-confidence-blend-back", UL,
     b"    if lock_owns:\n      # The locked radar target owns the command: no model-confidence blend\n",
     b"    if False:\n      # The locked radar target owns the command: no model-confidence blend\n",
     _BLEND),
  _m("gap-authority-model-path-fade-back", UL,
     b"  fade = 0.0 if lock_owns else _leave_fade(y_rel, curvature, gap_f, path_lat, leave_w)\n",
     b"  fade = _leave_fade(y_rel, curvature, gap_f, path_lat, leave_w)\n",
     _MODEL),
  _m("gap-authority-model-trust-back", UL,
     b"  trust = (radar_trust(gap_f, v_e, v_l) if lock_owns\n",
     b"  trust = (radar_trust(gap_f, v_e, v_l) if False\n",
     _MODEL),
  _m("gap-authority-model-path-credit-back", UL,
     b"  if lock_owns:\n    # Locked radar target: full lead-brake copy, no model-path credit.\n    path_credit = 1.0\n",
     b"  if False:\n    # Locked radar target: full lead-brake copy, no model-path credit.\n    path_credit = 1.0\n",
     _MODEL),
  _m("gap-authority-pullaway-max-back", UL,
     b"      # blend source so a rising confidence cannot fade the brake back in.\n"
     b"      free = A_MAX_MS2 if lock_owns else lead_free_accel(float(v_ego), v_ceiling, a_map, v_curve_cap)\n",
     b"      # blend source so a rising confidence cannot fade the brake back in.\n"
     b"      free = lead_free_accel(float(v_ego), v_ceiling, a_map, v_curve_cap)\n",
     _PULL),
)
