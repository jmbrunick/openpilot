"""NAPTurnModelEarlySlow mutation definitions (Dec 8: the model's filtered braking may start the slowdown
for a sharp, low-speed turn; our curve ceiling stays the backstop).

Each entry reverts one piece of the gate and must fail the pinned tests with an AssertionError.
"""
from tesla_preap_mutation_common import HistoricalMutation

M = "openpilot/selfdrive/nap/turn_model/tests/test_early_slow.py"
P = "openpilot/selfdrive/controls/tests/test_turn_model_early_slow_planner.py"
ES = "openpilot/selfdrive/nap/turn_model/early_slow.py"
LP = "openpilot/selfdrive/controls/lib/longitudinal_planner.py"

_DEFAULT = f"{M}::test_param_is_on_by_default_and_only_an_explicit_zero_turns_it_off"
_STRAIGHT = f"{M}::test_straight_road_is_a_no_op_whatever_the_model_asks"
_HIGHWAY = f"{M}::test_a_gentle_or_highway_bend_is_not_a_tight_turn"
_TIGHT = f"{M}::test_tight_threshold_is_100_m"
_FAST = f"{M}::test_a_fast_car_is_not_gated"
_CRAWL = f"{M}::test_a_crawl_that_asks_little_lateral_accel_is_not_gated"
_HORIZON = f"{M}::test_the_turn_beyond_the_horizon_does_not_gate"
_PERSIST = f"{M}::test_persist_gate_needs_the_braking_to_last_one_second"
_BLIP = f"{M}::test_a_short_blip_of_braking_never_activates"
_MILD = f"{M}::test_a_mild_request_never_activates"
_BEFORE = f"{M}::test_braking_before_the_turn_is_seen_does_not_count_toward_the_persist_time"
_FAR = f"{M}::test_the_far_horizon_plan_alone_is_never_enough"
_BLOCKED = f"{M}::test_lead_gap_lock_roundabout_gas_and_long_off_are_a_no_op"
_NOLIMIT = f"{M}::test_no_limit_does_not_block_it"
_BOUNDED = f"{M}::test_ceiling_is_bounded_in_decel_and_jerk_and_never_positive"
_FLOOR = f"{M}::test_ceiling_never_takes_the_car_below_our_corner_speed"
_RELEASE = f"{M}::test_it_releases_when_the_path_straightens_ramping_up_at_the_jerk_limit"
_SECOND = f"{M}::test_a_second_turn_waits_for_its_own_persist_time"
_STOPS = f"{M}::test_it_releases_when_the_model_stops_braking"
_MIDLEAD = f"{M}::test_a_lead_appearing_mid_turn_drops_the_ceiling_at_once"
_SLOWS = f"{P}::test_a_sharp_turn_slows_earlier_and_only_lowers_the_command"
_BACKSTOP = f"{P}::test_the_curve_ceiling_is_still_the_backstop"
_LEAD = f"{P}::test_a_live_lead_is_bit_identical_to_off"
_GAP = f"{P}::test_a_live_gap_lock_is_bit_identical_to_off"
_GAS = f"{P}::test_gas_and_long_off_are_bit_identical_to_off"
_OFFSW = f"{P}::test_off_switch_never_calls_the_module"
_PARAM = f"{P}::test_the_param_is_read_every_cycle_without_touching_the_planner_flag"
_PLBOUND = f"{P}::test_bounded_decel_and_jerk"


def _m(name, path, original, replacement, *tests):
  return HistoricalMutation(name=name, source_path=path, original=original, replacement=replacement,
                            test_nodes=tuple(tests))


MUTATIONS_M = (
  _m("turn-slow-default-off", ES,
     b"    return params.get_bool(PARAM_KEY) is not False\n",
     b"    return params.get_bool(PARAM_KEY) is True\n",
     _DEFAULT),
  _m("turn-slow-persist-gate-removed", ES,
     b"      if self.t_on >= ENTER_S:\n",
     b"      if self.t_on >= 0.0:\n",
     _PERSIST, _BLIP, _BEFORE),
  _m("turn-slow-enter-accel-any-braking", ES,
     b"    braking = self.af < A_ENTER and plan_agrees(",
     b"    braking = self.af < -0.05 and plan_agrees(",
     _MILD),
  _m("turn-slow-far-plan-agreement-dropped", ES,
     b"    braking = self.af < A_ENTER and plan_agrees(v, x.t_plan, x.v_plan)\n",
     b"    braking = self.af < A_ENTER\n",
     _FAR),
  _m("turn-slow-persist-clock-counts-before-the-gate", ES,
     b"      self.t_on = self.t_on + dt if (gate and braking) else 0.0\n",
     b"      self.t_on = self.t_on + dt if braking else 0.0\n",
     _BEFORE),
  _m("turn-slow-speed-limit-removed", ES,
     b"  if v <= 0.0 or v > V_MAX_MS or not ts",
     b"  if v <= 0.0 or not ts",
     _FAST),
  _m("turn-slow-radius-threshold-loosened", ES,
     b"K_TIGHT = 0.01  ",
     b"K_TIGHT = 0.004 ",
     _TIGHT, _HIGHWAY),
  _m("turn-slow-lateral-demand-gate-removed", ES,
     b"  return (v * v * k_max >= LAT_MIN_MS2), k_max, float(v_floor)\n",
     b"  return True, k_max, float(v_floor)\n",
     _CRAWL),
  _m("turn-slow-horizon-removed", ES,
     b"or t < 0.0 or t > HORIZON_S:\n",
     b"or t < 0.0:\n",
     _HORIZON),
  _m("turn-slow-decel-bound-removed", ES,
     b"self._floored(max(self.af, -A_MAX), v, v_floor)",
     b"self._floored(self.af, v, v_floor)",
     _BOUNDED, _PLBOUND),
  _m("turn-slow-corner-floor-removed", ES,
     b"self._floored(max(self.af, -A_MAX), v, v_floor)",
     b"self._floored(max(self.af, -A_MAX), v, 0.0)",
     _FLOOR),
  _m("turn-slow-entry-jerk-removed", ES,
     b"self._ramp(min(float(target), 0.0), a_cmd, JERK_IN, JERK_OUT, dt)",
     b"self._ramp(min(float(target), 0.0), a_cmd, 99.0, JERK_OUT, dt)",
     _BOUNDED),
  _m("turn-slow-release-jerk-removed", ES,
     b"self._ramp(max(a_cmd, 0.0) + 1.0, a_cmd, JERK_IN, JERK_OUT, dt)",
     b"self._ramp(max(a_cmd, 0.0) + 1.0, a_cmd, JERK_IN, 99.0, dt)",
     _RELEASE),
  _m("turn-slow-blocked-ignored", ES,
     b'  if x.blocked not in ("", "no_limit"):\n',
     b"  if False:\n",
     _BLOCKED, _MIDLEAD),
  _m("turn-slow-no-limit-blocks", ES,
     b'  if x.blocked not in ("", "no_limit"):\n',
     b'  if x.blocked != "":\n',
     _NOLIMIT),
  _m("turn-slow-stays-on-after-the-path-straightens", ES,
     b"      if self.t_off >= EXIT_S or not gate:\n",
     b"      if self.t_off >= EXIT_S:\n",
     _SECOND),
  _m("turn-slow-never-releases-on-model-recovery", ES,
     b"      releasing = (not gate) or self.af > A_EXIT\n",
     b"      releasing = not gate\n",
     _STOPS),
  _m("turn-slow-hook-removed", LP,
     b"      a_out = self._turn_early_slow(model, v_ego, a_cmd, a_out, blocked, curve_path, t_plan, v_plan)\n",
     b"      pass\n",
     _SLOWS),
  _m("turn-slow-hook-ignores-blocked", LP,
     b"a_out = self._turn_early_slow(model, v_ego, a_cmd, a_out, blocked, curve_path, t_plan, v_plan)",
     b'a_out = self._turn_early_slow(model, v_ego, a_cmd, a_out, "", curve_path, t_plan, v_plan)',
     _LEAD, _GAP, _GAS),
  _m("turn-slow-off-switch-ignored", LP,
     b"    if not self._turn_slow_on:\n      if self._turn_slow.ceiling is not None",
     b"    if False:\n      if self._turn_slow.ceiling is not None",
     _OFFSW),
  _m("turn-slow-param-not-reread", LP,
     b"      self._turn_slow_on = turn_param_enabled(self._params)\n      self._nav_turn_slow_on = nav_turn_slow_enabled(self._params)\n      self._sc_mode",
     b"      self._nav_turn_slow_on = nav_turn_slow_enabled(self._params)\n      self._sc_mode",
     _PARAM),
  _m("turn-slow-replaces-instead-of-min", LP,
     b"      a_out = min(float(a_out), float(tout.a_ceiling))\n",
     b"      a_out = float(tout.a_ceiling)\n",
     _BACKSTOP),
)
