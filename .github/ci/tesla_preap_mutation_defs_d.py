"""Curve-follow mutation definitions (see tesla_preap_longitudinal_mutations.py).

The continuous curve term (NAPCurveFollow) ships in shadow first. Each entry
breaks one rule of the term, its wiring, or the shadow guarantee (commands
and MAX untouched) and must fail the pinned tests with an AssertionError.
"""
from tesla_preap_mutation_common import (
  CURVE_FOLLOW_CARD_TEST_PATH,
  CURVE_FOLLOW_PLANNER_TEST_PATH,
  CURVE_FOLLOW_TEST_PATH,
  HistoricalMutation,
)


MUTATIONS_D = (
  # The time-based RELEASE_BEFORE_TIGHTEST_S buffer (finish slowing 0.5 s
  # before the tightest point) was removed on purpose: the curve law now
  # spreads the slowdown over the full remaining distance. The guard is
  # inverted: putting a time-based buffer back must fail.
  HistoricalMutation(
    name="full-distance-room-shortened",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'room = min_room + _softplus(float(d) - min_room, ROOM_SOFT_M)'
    ),
    replacement=(
      b'room = min_room + _softplus(float(d) - 0.5 * v - min_room, ROOM_SOFT_M)'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_raw_law_spreads_the_slowdown_over_the_full_distance",
    ),
  ),
  HistoricalMutation(
    name="spike-clip-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'if nb and kc[i] > SPIKE_MIN_K and kc[i] > SPIKE_RATIO * max(nb):'
    ),
    replacement=(
      b'if False and nb and kc[i] > SPIKE_MIN_K and kc[i] > SPIKE_RATIO * max(nb):'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_curvature_filter_clips_a_spike_and_opens_slowly",
    ),
  ),
  HistoricalMutation(
    name="k-filter-opens-as-fast-as-it-tightens",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'if x > cur else K_DOWN_TAU_S'
    ),
    replacement=(
      b'if x > cur else K_UP_TAU_S'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_curvature_filter_clips_a_spike_and_opens_slowly",
    ),
  ),
  HistoricalMutation(
    name="k-filter-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'self._kf[i] = cur + dt / (tau + dt) * (x - cur)'
    ),
    replacement=(
      b'self._kf[i] = x'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_curvature_filter_clips_a_spike_and_opens_slowly",
    ),
  ),
  HistoricalMutation(
    name="snr-accumulates-unsigned-curvature",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'k_mid = 0.5 * (float(ks[i]) + float(ks[i - 1]))'
    ),
    replacement=(
      b'k_mid = 0.5 * (abs(float(ks[i])) + abs(float(ks[i - 1])))'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_zero_mean_curvature_noise_does_not_accumulate_into_a_bend",
    ),
  ),
  HistoricalMutation(
    name="snr-gate-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'w[i] = _smooth01((abs(y) / std - SNR_S0) / (SNR_S1 - SNR_S0))'
    ),
    replacement=(
      b'w[i] = 1.0'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_high_position_std_silences_far_points_low_std_trusts_them",
    ),
  ),
  HistoricalMutation(
    name="position-std-ignored",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'std = max(STD_FLOOR_M, float(y_std[i]))'
    ),
    replacement=(
      b'std = STD_FLOOR_M'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_high_position_std_silences_far_points_low_std_trusts_them",
    ),
  ),
  HistoricalMutation(
    name="low-speed-gate-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'gate = 1.0 - (slow if not blinker else 0.0)'
    ),
    replacement=(
      b'gate = 1.0'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_low_speed_rules",
    ),
  ),
  HistoricalMutation(
    name="blinker-does-not-open-the-low-speed-gate",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'gate = 1.0 - (slow if not blinker else 0.0)'
    ),
    replacement=(
      b'gate = 1.0 - slow'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_low_speed_rules",
    ),
  ),
  HistoricalMutation(
    name="low-speed-horizon-cut-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'far_cut = slow * _smooth01((float(t) - LOW_HORIZON_S) / LOW_HORIZON_BAND_S)'
    ),
    replacement=(
      b'far_cut = 0.0'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_low_speed_rules",
    ),
  ),
  HistoricalMutation(
    name="lane-change-does-not-fade-the-term",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'ctx_ok = not (lane_change or rb_active or float(frame_drop_pct) > FRAME_DROP_MAX_PCT)'
    ),
    replacement=(
      b'ctx_ok = not (rb_active or float(frame_drop_pct) > FRAME_DROP_MAX_PCT)'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_lane_change_fades_the_term_out_without_a_step",
    ),
  ),
  HistoricalMutation(
    name="roundabout-funnel-does-not-fade-the-term",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'ctx_ok = not (lane_change or rb_active or float(frame_drop_pct) > FRAME_DROP_MAX_PCT)'
    ),
    replacement=(
      b'ctx_ok = not (lane_change or float(frame_drop_pct) > FRAME_DROP_MAX_PCT)'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_active_roundabout_funnel_fades_the_term_out",
    ),
  ),
  HistoricalMutation(
    name="frame-drops-do-not-fade-the-term",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'ctx_ok = not (lane_change or rb_active or float(frame_drop_pct) > FRAME_DROP_MAX_PCT)'
    ),
    replacement=(
      b'ctx_ok = not (lane_change or rb_active)'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_dropped_frames_fade_the_term_out_and_light_drops_do_not",
    ),
  ),
  HistoricalMutation(
    name="confidence-steps-instead-of-ramping",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'self._conf = min(1.0, max(0.0, self._conf + min(1.0, rate * dt) * (target - self._conf)))'
    ),
    replacement=(
      b'self._conf = target'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_lane_change_fades_the_term_out_without_a_step",
    ),
  ),
  HistoricalMutation(
    name="brake-build-jerk-limit-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'delta = max(err, -jerk * dt)'
    ),
    replacement=(
      b'delta = err'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_constant_radius_bend_slows_early_gently_and_to_the_table",
      f"{CURVE_FOLLOW_TEST_PATH}::test_curve_event_does_not_pulse_the_ceiling",
    ),
  ),
  HistoricalMutation(
    name="brake-release-rate-unbounded",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    # The brake release and the rising-ceiling bound are both comfort-jerk
    # limited (either alone bounds the output), so unbound both together.
    original=(
      b'      delta = min(err, jerk * dt)\n' +
      b'    self._brake = min(0.0, self._brake + delta)\n' +
      b'    out = self._brake + max(0.0, self._f)\n' +
      b'    # Bound a rising ceiling so a coast at 0 cannot snap to FREE in one\n' +
      b'    # frame when the event ends (_f may already have climbed). Exit +a\n' +
      b'    # uses the gate-release jerk (soft blend into Accel 1); a still-braking\n' +
      b'    # ceiling eases at comfort unless the path dropped.\n' +
      b'    if out > self.a:\n' +
      b'      rising_off_brake = self.a < 0.0 and not gated_off\n' +
      b'      rel = (COMFORT_JERK_MS3 if rising_off_brake else GATE_RELEASE_JERK_MS3) * dt\n' +
      b'      out = min(out, self.a + rel)\n'
    ),
    replacement=(
      b'      delta = err\n' +
      b'    self._brake = min(0.0, self._brake + delta)\n' +
      b'    out = self._brake + max(0.0, self._f)\n'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_proportional_release_rate_is_bounded",
    ),
  ),
  HistoricalMutation(
    name="near-field-term-allowed-to-brake-hard",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'max(over, -NEAR_BRAKE_MAX_MS2)'
    ),
    replacement=(
      b'over'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_near_field_term_is_a_lift_not_a_brake",
    ),
  ),
  HistoricalMutation(
    name="apex-detection-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'self.passed = _smooth01((PEAK_RATIO0 - k_ahead / k_now) / PEAK_BAND)'
    ),
    replacement=(
      b'self.passed = 0.0'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_apex_detection_reads_the_path_peaking",
    ),
  ),
  # The old per-point "relief" was replaced by the curve-event latch: a
  # later S-bend still on the path holds the event (coast, no re-accel).
  HistoricalMutation(
    name="s-curve-hold-for-next-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'hold_for_next = bool(self._hold_ahead)'
    ),
    replacement=(
      b'hold_for_next = False'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_s_curve_family_regens_back_down_without_chatter_or_latch",
      f"{CURVE_FOLLOW_TEST_PATH}::test_s_curve_holds_speed_between_close_bends",
    ),
  ),
  HistoricalMutation(
    name="decel-limit-removed",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'a_c = min(FREE_A_MS2, max(a_c, -decel_limit_ms2(v, a_c)))'
    ),
    replacement=(
      b'a_c = min(FREE_A_MS2, a_c)'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_braking_never_exceeds_the_speed_dependent_decel_limit",
    ),
  ),
  HistoricalMutation(
    name="mode-param-unknown-value-not-shadow",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'return mode if mode in (MODE_OFF, MODE_SHADOW, MODE_ACTIVE) else DEFAULT_MODE'
    ),
    replacement=(
      b'return mode'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_mode_param_reader_defaults_to_shadow_and_clamps",
    ),
  ),
  HistoricalMutation(
    name="mode-param-default-is-active",
    source_path="openpilot/selfdrive/controls/lib/curve_follow.py",
    original=(
      b'DEFAULT_MODE = MODE_SHADOW'
    ),
    replacement=(
      b'DEFAULT_MODE = MODE_ACTIVE'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_TEST_PATH}::test_mode_param_reader_defaults_to_shadow_and_clamps",
    ),
  ),
  HistoricalMutation(
    name="shadow-overwrites-the-preview",
    source_path="openpilot/selfdrive/controls/lib/longitudinal_planner.py",
    original=(
      b'if self._cf_mode == MODE_ACTIVE:\n' +
      b'        self.curve_preview_a = a_cf'
    ),
    replacement=(
      b'if self._cf_mode != MODE_OFF:\n' +
      b'        self.curve_preview_a = a_cf'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_shadow_commands_are_bit_identical_to_off",
    ),
  ),
  HistoricalMutation(
    name="reactive-cap-skipped-when-untrusted",
    source_path="openpilot/selfdrive/controls/lib/longitudinal_planner.py",
    original=(
      b'cf_owns_curve = self._cf_mode == MODE_ACTIVE and self._cf_trusted and not self._cf_faulted'
    ),
    replacement=(
      b'cf_owns_curve = self._cf_mode == MODE_ACTIVE and not self._cf_faulted'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_dead_camera_keeps_the_reactive_cap_in_active",
    ),
  ),
  HistoricalMutation(
    name="reactive-cap-skipped-in-shadow",
    source_path="openpilot/selfdrive/controls/lib/longitudinal_planner.py",
    original=(
      b'cf_owns_curve = self._cf_mode == MODE_ACTIVE and self._cf_trusted and not self._cf_faulted'
    ),
    replacement=(
      b'cf_owns_curve = self._cf_mode != MODE_OFF and self._cf_trusted and not self._cf_faulted'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_reactive_cap_stays_unless_active_and_trusted",
    ),
  ),
  HistoricalMutation(
    name="fault-does-not-latch",
    source_path="openpilot/selfdrive/controls/lib/longitudinal_planner.py",
    original=(
      b'      self._cf_faulted = True\n' +
      b'      self._cf_trusted = False'
    ),
    replacement=(
      b'      self._cf_trusted = False'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_a_fault_latches_and_the_old_preview_stays",
    ),
  ),
  HistoricalMutation(
    name="log-failure-reaches-the-command",
    source_path="openpilot/selfdrive/controls/lib/longitudinal_planner.py",
    original=(
      b'    except Exception:\n' +
      b'      pass  # logging must never touch the command'
    ),
    replacement=(
      b'    except ZeroDivisionError:\n' +
      b'      pass  # logging must never touch the command'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_a_logging_exception_cannot_touch_the_command",
    ),
  ),
  HistoricalMutation(
    name="shadow-retires-the-max-cap",
    source_path="openpilot/selfdrive/car/card.py",
    original=(
      b'curve_follow_on = getattr(self, "_curve_follow_mode", MODE_SHADOW) == MODE_ACTIVE'
    ),
    replacement=(
      b'curve_follow_on = getattr(self, "_curve_follow_mode", MODE_SHADOW) != MODE_SHADOW'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_CARD_TEST_PATH}::test_off_and_shadow_still_cap_max_in_a_bend",
    ),
  ),
  HistoricalMutation(
    name="active-keeps-the-max-cap",
    source_path="openpilot/selfdrive/car/card.py",
    original=(
      b'curve_follow_on = getattr(self, "_curve_follow_mode", MODE_SHADOW) == MODE_ACTIVE'
    ),
    replacement=(
      b'curve_follow_on = False'
    ),
    test_nodes=(
      f"{CURVE_FOLLOW_CARD_TEST_PATH}::test_active_never_touches_max",
    ),
  ),
  # Nov 17: the curve ceiling is an input to the unified controller's
  # jerk-limited target, so the follow state cannot wind up under a bend.
  HistoricalMutation(
    name="curve-ceiling-not-passed-to-the-lead-controller",
    source_path="openpilot/selfdrive/controls/lib/longitudinal_planner.py",
    original=b"          a_ceiling=a_curve,\n",
    replacement=b"          a_ceiling=None,\n",
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_follow_state_does_not_wind_up_above_the_bend",
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_lead_brake_mid_curve_builds_from_the_curve_command",
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_gap_lock_lead_braking_mid_curve_builds_from_the_curve_command",
    ),
  ),
  HistoricalMutation(
    name="lead-controller-ignores-the-curve-ceiling",
    source_path="openpilot/selfdrive/controls/lib/unified_lead.py",
    original=b"      target = min(float(target), float(a_ceiling))\n",
    replacement=b"      target = float(target)\n",
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_ceiling_handover_mid_curve_is_released_not_stepped",
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_curve_release_with_a_faster_lead_is_smooth_and_no_windup",
    ),
  ),
  HistoricalMutation(
    name="curve-ceiling-backstop-removed",
    source_path="openpilot/selfdrive/controls/lib/longitudinal_planner.py",
    original=b"      self.output_a_target = min(float(self.output_a_target), a_curve)\n",
    replacement=b"      pass\n",
    test_nodes=(
      f"{CURVE_FOLLOW_PLANNER_TEST_PATH}::test_ceiling_that_deepens_in_one_frame_still_caps_every_frame",
    ),
  ),
)
