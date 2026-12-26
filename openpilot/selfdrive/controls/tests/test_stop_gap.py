"""Stop gap (stop_gap.py): settle ~3 m behind a lead coming to a full stop."""
import math

from openpilot.selfdrive.controls.lib import stop_gap as sg
from openpilot.selfdrive.controls.lib.unified_lead import STOP_DISTANCE_M, UnifiedLeadController


class _P:
  def __init__(self, value=None, raises=False):
    self.value, self.raises = value, raises

  def get_bool(self, key):
    assert key == sg.STOP_GAP_PARAM
    if self.raises:
      raise KeyError(key)
    return self.value



def _step(c: UnifiedLeadController, on: bool, *, gap: float, v_ego: float, v_lead: float, a_lead: float,
          gap_set_override_m: float | None = None) -> float:
  return c.step(dt=0.05, present=True, gap=gap, v_ego=v_ego, v_lead=v_lead, a_lead=a_lead,
                t_follow=1.9, lead_id=("radar", 1), gap_set_override_m=gap_set_override_m,
                stop_gap_on=on)


def _law(g: float, vl: float, al: float) -> float:
  return 0.5

def test_constants_unchanged():
  assert sg.STOP_GAP_SETTLE_M == 3.0
  assert STOP_DISTANCE_M == 3.0  # unified 3.0 m standstill buffer matches STOP_GAP_SETTLE_M
  assert sg.STOP_GAP_FLOOR_M < sg.STOP_GAP_SETTLE_M


def test_param_default_on():
  assert sg.stop_gap_param_enabled(_P(True))
  assert sg.stop_gap_param_enabled(_P(raises=True))
  assert not sg.stop_gap_param_enabled(_P(False))


def test_commitment():
  assert sg.commitment(0.0, 0.0) == 1.0                 # standing lead
  assert sg.commitment(0.0, 1.0) == 0.0                 # moving off
  assert sg.commitment(10.0, 0.0) == 0.0                # cruising
  assert sg.commitment(1.0, 0.0) == 0.0                 # steady crawl is not a stop
  assert sg.commitment(10.0, -2.5) == 1.0               # 4 s to stop
  assert sg.commitment(10.0, -1.0) == 0.0               # 10 s to stop
  assert sg.commitment(10.0, -1.0, hint=True) > 0.0     # a stop ahead starts it sooner
  assert sg.commitment(10.0, -0.1) == 0.0               # mild ease is not a stop


def test_stop_accel_lands_at_settle():
  # 10 m/s, stopped lead 53 m ahead: constant decel to 3 m short of it.
  a = sg.stop_accel(53.0, 10.0, 0.0, 0.0)
  assert math.isclose(a, -100.0 / (2 * 50.0), rel_tol=1e-6)
  # Stopped 2 m short of the settle point: creep, gently, only at walking pace.
  assert 0.0 < sg.stop_accel(5.0, 0.0, 0.0, 0.0) <= sg.A_CREEP_MS2
  assert sg.stop_accel(5.0, 2.0, 0.0, 0.0) < 0.0
  # At / inside the settle point while moving: stop.
  assert sg.stop_accel(3.0, 1.0, 0.0, 0.0) == sg.A_STOP_MIN_MS2_CMD
  assert sg.stop_accel(3.0, 0.0, 0.0, 0.0) == 0.0


def test_disabled_is_identity():
  s = sg.StopGap()
  out = s.apply(-1.7, dt=0.05, enabled=False, gap=25.0, v_ego=5.0, v_lead=5.0, a_lead=-2.0,
                law=lambda *a: 0.0, gap_set_m=15.0, stop_distance_m=6.0)
  assert out == -1.7 and s.w == 0.0 and s.should_stop() is None


def test_cruise_is_identity():
  s = sg.StopGap()
  for _ in range(100):
    out = s.apply(-0.3, dt=0.05, enabled=True, gap=30.0, v_ego=12.0, v_lead=12.0, a_lead=-0.2,
                  law=lambda *a: 0.0, gap_set_m=28.8, stop_distance_m=6.0)
  assert out == -0.3 and s.w == 0.0


def test_controller_unchanged_when_off_or_not_stopping():
  """Steady follow: the published command is bit-for-bit the same on and off."""
  for v_lead, a_lead in ((12.0, 0.0), (12.0, -0.5), (1.0, 0.0)):
    on, off = UnifiedLeadController(), UnifiedLeadController()
    for _ in range(200):
      a_on = _step(on, True, gap=25.0, v_ego=12.0, v_lead=v_lead, a_lead=a_lead)
      a_off = _step(off, False, gap=25.0, v_ego=12.0, v_lead=v_lead, a_lead=a_lead)
    assert a_on == a_off


def test_controller_brakes_less_behind_a_stopping_lead():
  """Lead braking to a stop 25 m ahead at the same speed: the law mirrors the
  lead's decel (holding ~25 m); the stop regime plans to land 3 m back."""
  on, off = UnifiedLeadController(), UnifiedLeadController()
  for _ in range(20):
    a_on = _step(on, True, gap=25.0, v_ego=6.0, v_lead=6.0, a_lead=-2.0)
    a_off = _step(off, False, gap=25.0, v_ego=6.0, v_lead=6.0, a_lead=-2.0)
  assert a_off < -1.5
  assert -1.5 < a_on < 0.0
  assert on.stop_gap_w > 0.8


def test_gap_lock_keeps_its_meters():
  on, off = UnifiedLeadController(), UnifiedLeadController()
  for _ in range(20):
    kw = {"gap": 25.0, "v_ego": 6.0, "v_lead": 6.0, "a_lead": -2.0, "gap_set_override_m": 25.0}
    assert _step(on, True, **kw) == _step(off, False, **kw)


def test_should_stop_owned_and_launch():
  s = sg.StopGap()
  law = _law
  for _ in range(40):
    s.apply(0.0, dt=0.05, enabled=True, gap=3.1, v_ego=0.0, v_lead=0.0, a_lead=0.0,
            law=law, gap_set_m=6.0, stop_distance_m=6.0)
  assert s.should_stop() is True and s.launch_armed
  # Lead moves off: should-stop released, launch law blends in.
  for _ in range(10):
    out = s.apply(0.0, dt=0.05, enabled=True, gap=3.5, v_ego=0.0, v_lead=1.0, a_lead=1.0,
                  law=law, gap_set_m=7.9, stop_distance_m=6.0)
  assert s.should_stop() is False
  assert out > 0.3
