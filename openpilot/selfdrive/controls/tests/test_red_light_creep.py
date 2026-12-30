"""Known still-red light: a creeping lead only gets a gentle creep-up, not a launch."""
from openpilot.selfdrive.controls.lib.unified_lead import UnifiedLeadController, RED_CREEP_A_MAX_MS2


def _run(red_still, lead_accel, lead_vmax, seconds=4.0, gap0=3.4):
  ctrl = UnifiedLeadController()
  for _ in range(30):
    ctrl.step(dt=0.05, present=True, gap=gap0, v_ego=0.0, v_lead=0.0, a_lead=0.0,
              t_follow=1.9, lead_id=("radar", 1), v_ceiling=13.4, red_still=red_still)
  v_ego = 0.0
  v_lead = 0.0
  gap = gap0
  cmds = []
  speeds = []
  for _ in range(int(seconds / 0.05)):
    v_lead = min(lead_vmax, v_lead + lead_accel * 0.05)
    cmd = ctrl.step(dt=0.05, present=True, gap=gap, v_ego=v_ego, v_lead=v_lead,
                    a_lead=lead_accel if v_lead < lead_vmax else 0.0,
                    t_follow=1.9, lead_id=("radar", 1), v_ceiling=13.4, red_still=red_still)
    cmds.append(cmd)
    v_ego = max(0.0, v_ego + cmd * 0.05)
    speeds.append(v_ego)
    gap = max(0.0, gap + (v_lead - v_ego) * 0.05)
  return cmds, speeds, gap


def test_red_creep_is_gentle_not_a_launch():
  cmds, speeds, _ = _run(True, lead_accel=0.45, lead_vmax=1.2)
  assert max(cmds) <= RED_CREEP_A_MAX_MS2 + 1e-6
  assert max(speeds) <= 1.0 + 0.05


def test_same_creep_without_red_launches():
  cmds, _, _ = _run(False, lead_accel=0.45, lead_vmax=1.2)
  assert max(cmds) > 0.4


def test_red_clear_departure_launches():
  cmds, _, _ = _run(True, lead_accel=1.2, lead_vmax=6.0)
  assert max(cmds) > 0.4


def test_green_releases_red_creep_limit():
  ctrl = UnifiedLeadController()
  for _ in range(30):
    ctrl.step(dt=0.05, present=True, gap=3.4, v_ego=0.0, v_lead=0.0, a_lead=0.0,
              t_follow=1.9, lead_id=("radar", 1), v_ceiling=13.4, red_still=True)
  v_ego = 0.0
  v_lead = 0.0
  gap = 3.4
  cmds = []
  for i in range(80):
    red = i < 30
    v_lead = min(6.0, v_lead + 1.0 * 0.05) if i >= 30 else min(1.2, v_lead + 0.45 * 0.05)
    cmd = ctrl.step(dt=0.05, present=True, gap=gap, v_ego=v_ego, v_lead=v_lead, a_lead=0.8,
                    t_follow=1.9, lead_id=("radar", 1), v_ceiling=13.4, red_still=red)
    cmds.append(cmd)
    v_ego = max(0.0, v_ego + cmd * 0.05)
    gap = max(0.0, gap + (v_lead - v_ego) * 0.05)
  assert max(cmds[:30]) <= RED_CREEP_A_MAX_MS2 + 1e-6
  assert max(cmds[30:]) > 0.4
