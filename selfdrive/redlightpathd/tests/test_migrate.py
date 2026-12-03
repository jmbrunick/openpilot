"""One-time On default migration for NAPRedLightPathExp."""
from openpilot.system.manager.nap_redlight_path_migrate import (
  MARKER,
  PARAM,
  migrate_red_light_path_exp_default_on,
)


class FakeParams:
  def __init__(self, store=None):
    self.store = dict(store or {})
    self.writes = []

  def get_bool(self, key):
    return bool(self.store.get(key, False))

  def put_bool(self, key, val, block=False):
    self.store[key] = bool(val)
    self.writes.append((key, bool(val), block))


def test_stored_off_from_old_default_is_turned_on_once():
  # Justin's device: the key was written as 0 when the experiment shipped Off.
  params = FakeParams({PARAM: False})
  assert migrate_red_light_path_exp_default_on(params) is True
  assert params.get_bool(PARAM) is True
  assert params.get_bool(MARKER) is True


def test_fresh_device_with_no_stored_value_is_turned_on():
  params = FakeParams()
  assert migrate_red_light_path_exp_default_on(params) is True
  assert params.get_bool(PARAM) is True
  assert params.get_bool(MARKER) is True


def test_already_on_still_sets_the_marker():
  params = FakeParams({PARAM: True})
  assert migrate_red_light_path_exp_default_on(params) is True
  assert params.get_bool(PARAM) is True
  assert params.get_bool(MARKER) is True


def test_later_manual_off_sticks_once_the_marker_is_set():
  params = FakeParams({PARAM: False, MARKER: True})
  assert migrate_red_light_path_exp_default_on(params) is False
  assert params.get_bool(PARAM) is False
  assert params.writes == []


def test_already_on_with_marker_is_left_alone():
  params = FakeParams({PARAM: True, MARKER: True})
  assert migrate_red_light_path_exp_default_on(params) is True
  assert params.writes == []


def test_second_boot_does_not_override_a_manual_off():
  params = FakeParams({PARAM: False})
  migrate_red_light_path_exp_default_on(params)
  params.put_bool(PARAM, False)  # user turned it Off after the migration
  writes_after_off = list(params.writes)
  assert migrate_red_light_path_exp_default_on(params) is False
  assert params.get_bool(PARAM) is False
  assert params.writes == writes_after_off
