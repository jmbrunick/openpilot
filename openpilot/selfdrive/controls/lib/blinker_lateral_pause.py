"""Blinker-lamp lateral pause.

Any single lit indicator lamp means the driver is turning. Tesla lamps stay
on after the stalk returns, so the hold follows leftBlinker / rightBlinker,
not the stalk enum. Soft-lat Off still releases steering (clears latActive)
while staying engaged. Soft-lat On keeps latActive on lamp latch — the
handoff owns yield / re-enable inhibit / resume — but this helper still
latches a *driver turn* for the soft-lat re-enable gate. Long stays
engaged through that latch.

Those lamp bits flash: they go dark between blinks. Latch turn-active as
soon as one lamp is seen, and keep it through flash gaps until both lamps
have been dark for longer than one flash (~1s). Stalk returning to center
does not end the turn.

After the turn is complete, keep lateral released until the wheel is no
longer held (steeringPressed). This helper only pauses lat. Pre-AP's
engagement FSM does not drop longitudinal on a driver turn; long stays
engaged (lead/map braking and accel still apply). Brake still uses the
silent long-pause path.

Automatic lane change is the other blinker user. OP drives the lamps while
ALC is armed or in progress, so those flashes must not pause lat or latch a
driver turn. Gate pause off when ALC is active, and on a stalk *tip*
(LEFT/RIGHT then IDLE within STALK_TIP_HOLD_S=0.40s) so the driver's own
lamps cannot kill latActive before DesireHelper arms. A held LEFT/RIGHT
past that window is a driver turn at any speed when ALC is not latched.

While ALC is armed / in progress, or leftover keep-alive is still
flashing, a same-direction physical stalk (turnSignalStalkState, not the
bulb bit) must stay LEFT/RIGHT past STALK_ALC_TURN_HOLD_S (1.0s) to cancel
ALC and pause lat as a turn. A shorter same-direction hold does not force
a turn. Opposite uses the 0.40s window. After that turn, lamps dark ~1s
then hand release resumes lat. Leftover keep-alive flashes after ALC stay
ungated until ~1s of continuous dark, unless the stalk hold takes over.

Hazards (both lamps) do not pause and do not start a lane change.
No map or OSM junction check.

A faster / higher-torque corner sets EPAS hands-on >= 2 (steeringDisengage)
before steeringPressed's 5-frame debounce. That torque must keep the
lat-pause latch and must not drop cruiseEnabled. On Pre-AP that drop is
EventName.pcmDisable — HUD "Steering Disengaged". Panda tesla_preap keeps
controls_allowed on the same hands-on during a blinker-latched driver turn
(flash panda after pull). Without that firmware, selfdrived fires
controlsMismatch after the Python hold ends.
"""

from openpilot.selfdrive.controls.lib.lane_change_nudge import (
  tipped_lane_change_driver_release,
)
from openpilot.selfdrive.controls.lib.stalk_tip_turn import StalkTipTurn

# Match controlsd / card (openpilot.common.realtime.DT_CTRL).
DT_CTRL = 0.01

# Longer than one Tesla indicator off-period (~0.3s at 90 flashes/min).
LAMP_OFF_DEBOUNCE_S = 1.0

# NAP lc_commit_target: for this long after ALC ends, a lamp with the
# physical stalk at IDLE is a leftover keep-alive flash, never a driver
# turn (so it cannot pause lat or latch a turn for the handoff). A real
# turn moves the stalk (held LEFT/RIGHT) and is classified first.
POST_ALC_LAMP_GRACE_S = 3.0


def _log_hold_state(old, new):
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event("nap_blinker_hold", old=old, new=new)
  except Exception:
    pass


def blinker_pauses_lateral(left_blinker, right_blinker) -> bool:
  return bool(left_blinker) != bool(right_blinker)


def stalk_is_left_or_right(stalk_state) -> bool:
  return int(stalk_state or 0) in (1, 2)


def blinker_turn_blocks_steering_disengage(left_blinker, right_blinker,
                                          stalk_state=0, hold=None,
                                          emergency=False, alc_confirm=False) -> bool:
  """Do not USER_DISABLE on hands-on / EPAS reject during a driver turn.

  During a tipped lane change (including the flash-dark gap), an
  emergency yank must still disengage. A same-direction confirm does
  not: callers leave ``emergency`` false and this gate stays closed.

  Hold state can lag a frame or expire on a Tesla lamp self-cancel while
  the stalk is still LEFT/RIGHT. Raw one-lamp XOR and the physical stalk
  are the hard gate; hold.blocks_steer_disengage covers flash gaps and
  the post-turn hand-on window.

  Genuine hard faults (door, gear, stalk cancel, permanent steer fault)
  are separate events and are not suppressed here. Hazards (both lamps)
  are not a turn. A latched stalk is not ``alc_confirm``.
  """
  if alc_confirm and tipped_lane_change_driver_release(
      same_direction=False, emergency=bool(emergency)):
    return False
  if blinker_pauses_lateral(left_blinker, right_blinker):
    return True
  if stalk_is_left_or_right(stalk_state):
    return True
  return hold is not None and bool(hold.blocks_steer_disengage)


def preap_blinker_pause_hides_controls_mismatch(*, brand, fingerprint,
                                                blocks_steer_disengage) -> bool:
  """True when panda !controlsAllowed is the expected blinker-turn override.

  tesla_preap drops controls_allowed on hands-on >= 2 (and EPAS 6-9). During
  a lat-paused driver turn that is the driver steering, not a real cancel.
  Hiding that disagreement prevents EventName.controlsMismatch (2.0s) from
  fully disabling while the lamps are still flashing.
  """
  return (brand == "tesla"
          and fingerprint == "TESLA_MODEL_S_PREAP"
          and bool(blocks_steer_disengage))


def pause_gated_by_alc(*, alc_active, stalk_is_turn=False, **_unused) -> bool:
  """True when lamps are ALC, not a driver turn.

  stalk_is_turn is the already-classified driver-turn predicate (0.40s
  from idle; 1.0s same-direction during ALC/keep-alive). Speed is not
  part of this decision.
  """
  if stalk_is_turn:
    return False
  return bool(alc_active)


class BlinkerLateralHold:
  """Process-local latch: one lamp starts a pause; flash gaps stay paused;
  hand-on keeps it after the turn is complete. ALC keep-alive is not a turn."""

  def __init__(self):
    self.holding = False
    self.turn_active = False
    self._dark_s = 0.0
    self._alc_keep = False
    self._alc_dark_s = 0.0
    self._alc_direction = 0
    self._tip_turn = StalkTipTurn()
    self._prev_alc_active = False
    self._post_alc_s = 0.0
    self._state_name = "idle"

  @property
  def state_name(self) -> str:
    """Debug: idle | alc_keep | turn | post_turn_hold."""
    if self.turn_active:
      return "turn"
    if self.holding:
      return "post_turn_hold"
    if self._alc_keep:
      return "alc_keep"
    return "idle"

  def _reset(self):
    self.holding = False
    self.turn_active = False
    self._dark_s = 0.0
    self._alc_keep = False
    self._alc_dark_s = 0.0
    self._alc_direction = 0
    self._tip_turn.reset()
    self._prev_alc_active = False
    self._post_alc_s = 0.0

  @property
  def blocks_steer_disengage(self) -> bool:
    # Driver-turn pause, post-turn hand-on, ALC keep-alive (including
    # leftover flashes), or the unclassified tip window must not
    # USER_DISABLE cruise.
    return self.holding or self.turn_active or self._alc_keep or self._tip_turn.is_pending

  def _enter_alc_keep(self, direction=0):
    self.turn_active = False
    self.holding = False
    self._dark_s = 0.0
    self._alc_keep = True
    self._alc_dark_s = 0.0
    if direction in (1, 2) and self._alc_direction not in (1, 2):
      self._alc_direction = direction

  def update(self, left_blinker, right_blinker, steering_pressed, *,
             engaged=True, dt=None, alc_active=False, v_ego=0.0,
             stalk_state=0, steering_disengage=False, driver_turn=False) -> bool:
    """``driver_turn``: controlsd's lane-change turn mode (lane_change_turn).
    Treated like a latched stalk: a driver turn, not ALC keep-alive."""
    if dt is None:
      dt = DT_CTRL
    paused = self._update(left_blinker, right_blinker, steering_pressed, engaged=engaged, dt=dt,
                          alc_active=alc_active, v_ego=v_ego, stalk_state=stalk_state,
                          steering_disengage=steering_disengage, driver_turn=driver_turn)
    name = self.state_name
    if name != self._state_name:
      _log_hold_state(self._state_name, name)
      self._state_name = name
    return paused

  def _update(self, left_blinker, right_blinker, steering_pressed, *,
              engaged, dt, alc_active, v_ego, stalk_state, steering_disengage, driver_turn) -> bool:
    if self._prev_alc_active and not alc_active:
      self._post_alc_s = POST_ALC_LAMP_GRACE_S
    elif alc_active:
      self._post_alc_s = 0.0
    else:
      self._post_alc_s = max(self._post_alc_s - dt, 0.0)
    self._prev_alc_active = bool(alc_active)

    if not engaged:
      self._reset()
      return False

    # Hands-on >= 2 / EPAS reject is the faster-corner override. It can
    # rise before the torsion-bar steeringPressed debounce (5 frames).
    steering_pressed = bool(steering_pressed) or bool(steering_disengage)

    self._tip_turn.update(stalk_state, dt)
    one_lamp = blinker_pauses_lateral(left_blinker, right_blinker)
    both_dark = (not left_blinker) and (not right_blinker)
    lamp_dir = 1 if (left_blinker and not right_blinker) else (
      2 if (right_blinker and not left_blinker) else 0)
    if ((alc_active or self._alc_keep) and lamp_dir in (1, 2) and
        self._alc_direction not in (1, 2)):
      self._alc_direction = lamp_dir
    alc_latched = bool(alc_active) or self._alc_keep
    stalk_is_turn = self._tip_turn.is_driver_turn(
      alc_latched=alc_latched, alc_direction=self._alc_direction)

    # Physical stalk held long enough: driver turn. Pause even if
    # DesireHelper still has ALC armed for a frame. While the stalk is
    # still LEFT/RIGHT, do not count flash-gap dark toward turn-end.
    if stalk_is_turn or driver_turn:
      self._alc_keep = False
      self._alc_dark_s = 0.0
      self._alc_direction = 0
      self.turn_active = True
      self._dark_s = 0.0
    elif (not (self.turn_active or self.holding) and
          (pause_gated_by_alc(alc_active=alc_active) or self._tip_turn.tip_event)):
      direction = self._tip_turn.tip_direction or lamp_dir
      self._enter_alc_keep(direction)
      return False
    elif self._tip_turn.is_pending:
      # Not yet tip vs turn. Do not pause and do not latch a turn from
      # the driver's lamps — a tip will arm ALC on IDLE.
      if self.turn_active or self.holding:
        return True
      return False

    if self._alc_keep:
      if both_dark:
        self._alc_dark_s += dt
        if self._alc_dark_s >= LAMP_OFF_DEBOUNCE_S:
          self._alc_keep = False
          self._alc_dark_s = 0.0
          self._alc_direction = 0
          # Lane change ended with the driver still steering (e.g. turned
          # at the intersection mid-change): same post-turn hand-on hold,
          # so a hands-on edge does not USER_DISABLE until they let go.
          if steering_pressed:
            self.holding = True
      else:
        # Still the ALC keep-alive (or its leftover flashes), including gaps.
        self._alc_dark_s = 0.0
        if lamp_dir in (1, 2) and self._alc_direction not in (1, 2):
          self._alc_direction = lamp_dir
      if self._alc_keep:
        self.turn_active = False
        self.holding = False
        return False

    if (one_lamp and not (self.turn_active or self.holding) and self._post_alc_s > 0.0 and
        not stalk_is_left_or_right(stalk_state)):
      # Leftover lamp just after a lane change ended (stalk at IDLE): still
      # ALC keep-alive. Steering stays on.
      self._enter_alc_keep(lamp_dir)
      return False

    if one_lamp:
      self.turn_active = True
      self._dark_s = 0.0
    elif self.turn_active:
      if both_dark:
        # High EPS torque means the driver is still in the corner.
        # Do not treat lamp-dark (flash gap or Tesla self-cancel) as
        # turn-complete while they are wrenching the wheel.
        if steering_disengage:
          self._dark_s = 0.0
        else:
          self._dark_s += dt
          if self._dark_s >= LAMP_OFF_DEBOUNCE_S:
            self.turn_active = False
            self._dark_s = 0.0
      else:
        # Hazards (both lamps) are not a turn.
        self.turn_active = False
        self._dark_s = 0.0

    if self.turn_active:
      self.holding = True
      return True
    if self.holding and steering_pressed:
      return True
    self.holding = False
    return False


def lat_active_with_blinker_pause(*, active, steer_fault_temporary, steer_fault_permanent,
                                  standstill, steer_at_standstill,
                                  left_blinker, right_blinker,
                                  steering_pressed=False, hold=None, dt=None,
                                  alc_active=False, v_ego=0.0, stalk_state=0,
                                  steering_disengage=False, engaged=None,
                                  soft_lat_on=False, driver_turn=False) -> bool:
  """Blinker lamp latch vs latActive.

  Always updates *hold* so a driver-turn (not ALC tip/keep-alive) is
  still detected for the soft-lat re-enable gate.
  When soft-lat is On, lamp latch must not clear latActive — the
  handoff owns yield / inhibit / resume. Soft-lat Off keeps today's
  pause so a held turn still frees the wheel.
  """
  lat_active = bool(active) and not steer_fault_temporary and not steer_fault_permanent and \
               (not standstill or steer_at_standstill)
  if engaged is None:
    engaged = active
  if hold is not None:
    paused = hold.update(left_blinker, right_blinker, steering_pressed,
                         engaged=bool(engaged), dt=dt, alc_active=alc_active,
                         v_ego=v_ego, stalk_state=stalk_state,
                         steering_disengage=steering_disengage,
                         driver_turn=driver_turn)
  else:
    gated = pause_gated_by_alc(alc_active=alc_active)
    paused = blinker_pauses_lateral(left_blinker, right_blinker) and not gated
  if paused and not soft_lat_on:
    return False
  return lat_active
