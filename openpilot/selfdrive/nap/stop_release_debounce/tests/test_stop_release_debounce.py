import pytest

from opendbc.car.car_helpers import interfaces
from openpilot.cereal import messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.radar_launch_filter import UnconfirmedRadarLaunchFilter
from openpilot.selfdrive.controls.lib.stop_gap import DEPART_CONFIRM_S, LeadDepartureTracker
from openpilot.selfdrive.nap.stop_release_debounce.stop_release_debounce import published_should_stop


class Params:
  def get(self, key, return_default=False):
    if key in ("NAPFollowDistance", "EVFollowDistanceCity", "EVFollowDistanceHwy"):
      return 2
    return None

  def get_bool(self, key):
    return key == "EVStopGap"

  def put(self, key, value):
    pass

  def put_bool(self, key, value):
    pass


class Inputs(dict):
  def __init__(self):
    services = ("carState", "radarState", "modelV2")
    super().__init__((s, getattr(messaging.new_message(s), s)) for s in services)
    self.logMonoTime = {"modelV2": 0}


def params(other=False):
  cp_vehicle = interfaces["TESLA_MODEL_S_PREAP"]
  cp = cp_vehicle.get_params("TESLA_MODEL_S_PREAP", {i: {} for i in range(8)}, [], alpha_long=False, is_release=False, docs=False)
  cp.openpilotLongitudinalControl = True
  cp.pcmCruise = False
  if other:
    cp.brand = "toyota"
    cp.carFingerprint = "TOYOTA_COROLLA"
  return cp


class Publish:
  def __init__(self, other=False):
    self.planner = LongitudinalPlanner(params(other), params=Params())
    self.sm = Inputs()

  def all_checks(self, service_list=None):
    return True

  def send(self, name, message):
    self.message = message.longitudinalPlan

  def run(self, decisions, speed=0.0):
    sm = self.sm
    sm.all_checks = self.all_checks
    sm["carState"].vEgo = speed
    out = []
    for decision in decisions:
      self.planner.output_should_stop = decision
      self.planner.publish(sm, self)
      assert bool(self.planner.output_should_stop) == decision
      assert self.message.aTarget == pytest.approx(self.planner.output_a_target)
      out.append(bool(self.message.shouldStop))
    return out


@pytest.fixture
def pub():
  return Publish()


def test_release_requires_full_tenth_of_a_second(pub):
  pub.planner.output_a_target = 0.5
  assert pub.run([True, False, False, False, False]) == [True, True, True, False, False]
  assert DT_MDL == pytest.approx(0.05)


@pytest.mark.parametrize("length", [1, 2])
def test_short_release_flicker_never_reaches_controller(pub, length):
  flicker = [True] + [False] * length + [True] + [False] * length + [True]
  assert all(pub.run(flicker))
  assert pub.run([False, False, False]) == [True, True, False]


def test_new_stop_is_immediate_and_next_launch_is_debounced(pub):
  assert pub.run([True, False, False, False, True, False, False, False]) == [True, True, True, False, True, True, True, False]


def test_initial_moving_plan_and_higher_speeds_are_unchanged(pub):
  assert pub.run([False, False], speed=10.0) == [False, False]
  assert pub.run([True, False, True, False], speed=10.0) == [True, False, True, False]


def test_creeping_start_is_debounced(pub):
  assert pub.run([True, False, False, False], speed=0.8) == [True, True, True, False]


def test_other_cars_are_unchanged():
  p = Publish(other=True)
  p.planner.mpc.source = LongitudinalPlanSource.cruise
  assert p.run([True, False, True, False]) == [True, False, True, False]


def test_existing_lead_departure_confirmation_is_preserved_and_adds_only_tenth(pub):
  tracker = LeadDepartureTracker()
  pub.run([True])
  departed_at = None
  released_at = None
  for i in range(20):
    departed = tracker.update(dt=DT_MDL, present=True, v_lead=0.8 + i * 0.05, d_rel=3.5 + i * 0.06, model_prob=1.0, v_ego=0.0)
    if departed and departed_at is None:
      departed_at = i
    if not pub.run([not departed])[0] and released_at is None:
      released_at = i
  assert departed_at is not None and released_at is not None
  assert departed_at * DT_MDL >= DEPART_CONFIRM_S
  assert (released_at - departed_at) * DT_MDL == pytest.approx(0.1)


def test_unconfirmed_radar_filter_fault_visibility_still_holds(pub):
  radar = UnconfirmedRadarLaunchFilter()
  decisions = []
  for braking in [True, False, False, False, False, False]:
    ignore = radar.should_ignore(
      dt=DT_MDL, brake_pressed=braking, v_ego=0.0, lead_present=True, radar=True, v_lead=0.0, d_rel=8.0, model_prob=0.0, visibility_clear=False
    )
    decisions.append(not ignore)
  assert all(pub.run(decisions))


def test_planners_do_not_share_state(pub):
  other = Publish()
  assert pub.run([True, False]) == [True, True]
  assert published_should_stop(other.planner, {"carState": other.sm["carState"]}) is False
