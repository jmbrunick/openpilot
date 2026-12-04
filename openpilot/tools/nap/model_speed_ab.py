#!/usr/bin/env python3
"""A/B: this branch's longitudinal planner vs a base commit's, Experimental Mode OFF, real MPC.

Both planners get the exact same message stream (randomized drives: cruise,
map limits and drops, Follow/Cap map modes, leads appearing / braking /
cutting in / leaving, curves in the model path, roundabout hints, gas
presses, disengagements, standstill) and every published longitudinalPlan is
compared field by field (timing fields excluded). Any difference fails.

It also runs the stock (non-Pre-AP) car with Experimental Mode ON, which this
branch must not change either.

Usage: model_speed_ab.py [--base 7d498afd15] [--drives 40] [--frames 2400]
Needs the scons-built MPC (selfdrive/controls/lib/longitudinal_mpc_lib).
"""
import argparse
import importlib.util
import os
import subprocess
import sys
import tempfile

import logging

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)

from opendbc.car.structs import car

from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants

SKIP = {"processingDelay", "solverExecutionTime"}
T = np.array(ModelConstants.T_IDXS)


def load_base(rev):
  src = subprocess.check_output(["git", "-C", ROOT, "show", f"{rev}:selfdrive/controls/lib/longitudinal_planner.py"])
  d = tempfile.mkdtemp()
  p = os.path.join(d, "base_longitudinal_planner.py")
  open(p, "wb").write(src)
  spec = importlib.util.spec_from_file_location("base_longitudinal_planner", p)
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m.LongitudinalPlanner


class Params:
  def __init__(self, map_mode, accel, follow):
    self.map_mode, self.accel, self.follow = map_mode, accel, follow

  def get(self, key, return_default=False):
    return {"NAPFollowDistance": self.follow, "NAPFollowDistanceCity": self.follow, "NAPFollowDistanceHwy": self.follow,
            "NAPMapSpeedAccel": self.accel, "NAPMapSpeedMode": self.map_mode, "NAPMapSpeedOffsetMph": 0,
            "NAPMapSpeedLookahead": 2, "NAPCurveFollow": 2, "NAPSightCap": 1}.get(key)

  def get_bool(self, key):
    return {"NAPAdaptiveAccel": False, "NAPHypermile": False, "NAPHypermileHillClimb": True,
            "NAPFollowDistanceSplitMigrated": True, "NAPGapLock": True, "NAPObstacleBrake": False}.get(key, False)

  def put_bool(self, key, value):
    pass

  def put(self, key, value):
    pass


def carparams(preap=True):
  p = car.CarParams.new_message()
  p.brand = "tesla"
  p.carFingerprint = "TESLA_MODEL_S_PREAP" if preap else "TESLA_MODEL_3"
  p.openpilotLongitudinalControl = True
  p.pcmCruise = False
  p.steerRatio = 15.75
  p.wheelbase = 2.959
  p.vEgoStopping = 0.5
  p.longitudinalActuatorDelay = 0.3
  return p


class SM(dict):
  def __init__(self, d, mono):
    super().__init__(d)
    self.logMonoTime = {"modelV2": mono, "carState": mono, "pathObstacleVisionNAP": 0}
    self.seen = {"pathObstacleVisionNAP": False}

  @staticmethod
  def all_checks(service_list):
    return True


def drive(rng, frames, exp_mode):
  """Yield SubMaster-like dicts for one randomized drive (20 Hz)."""
  v = float(rng.uniform(0, 30))
  lim = float(rng.choice([13.4, 20.1, 24.6, 29.1]))
  lead = None
  curv = 0.0
  engaged = True
  gas_t = 0
  rb = 0
  for k in range(frames):
    if rng.random() < 0.004:
      lim = float(rng.choice([8.9, 13.4, 17.9, 20.1, 24.6, 29.1, 31.3]))
    if lead is None and rng.random() < 0.01:
      lead = {"d": float(rng.uniform(8, 120)), "v": float(max(0.0, v + rng.uniform(-8, 4))), "a": float(rng.uniform(-2, 1)),
                  "y": float(rng.uniform(-2, 2)),
                  "id": int(rng.integers(1, 50))}
    elif lead is not None and rng.random() < 0.006:
      lead = None
    if lead is not None:
      lead["v"] = max(0.0, lead["v"] + lead["a"] * 0.05)
      lead["d"] = max(1.0, lead["d"] + (lead["v"] - v) * 0.05)
      if rng.random() < 0.02:
        lead["a"] = float(rng.uniform(-3, 1))
    if rng.random() < 0.01:
      curv = float(rng.choice([0.0, 0.0, 0.002, 0.005, 0.01, 0.02, -0.01]))
    if rng.random() < 0.003:
      engaged = not engaged
    if gas_t == 0 and rng.random() < 0.002:
      gas_t = int(rng.integers(5, 40))
    gas_t = max(0, gas_t - 1)
    if rb == 0 and rng.random() < 0.001:
      rb = 200
    rb = max(0, rb - 1)
    a_model = float(rng.normal(0.0, 0.5))
    v = float(max(0.0, v + rng.normal(0.0, 0.08) + 0.02 * (lim - v) * 0.05))
    radar = messaging.new_message("radarState").radarState
    if lead is not None:
      l1 = radar.leadOne
      l1.status, l1.dRel, l1.vLead, l1.aLeadK, l1.yRel = True, lead["d"], lead["v"], lead["a"], lead["y"]
      l1.vRel = lead["v"] - v
      l1.modelProb, l1.radar, l1.radarTrackId = 1.0, True, lead["id"]
    cs = messaging.new_message("carState").carState
    cs.vEgo, cs.aEgo = v, 0.0
    cs.vCruise = float(lim * 3.6) if rng.random() > 0.001 else 255.0
    cs.standstill = v < 0.1
    cs.gasPressed = gas_t > 0
    cs.enableLongControl = engaged
    cs.cruiseState.enabled = engaged
    cs.rightBlinker = bool(rb > 0 and rng.random() < 0.3)
    ctl = messaging.new_message("controlsState").controlsState
    ctl.longControlState = LongCtrlState.pid if engaged and gas_t == 0 else LongCtrlState.off
    ctl.curvature = curv
    sd = messaging.new_message("selfdriveState").selfdriveState
    # comma 0.11.3 removed SelfdriveState.experimentalMode; NAPModelSpeed is a param now,
    # so exp_mode only selects the case label here.
    sd.personality = log.LongitudinalPersonality.standard
    sd.enabled = engaged
    cc = messaging.new_message("carControl").carControl
    cc.orientationNED = [0.0, float(rng.normal(0, 0.02)), 0.0]
    lpm = messaging.new_message("vehicleParameters").vehicleParameters
    md = messaging.new_message("modelV2").modelV2
    md.position.x = (v * T).tolist()
    md.position.y = (0.5 * curv * (v * T) ** 2).tolist()
    md.position.z = np.zeros_like(T).tolist()
    md.position.yStd = (0.1 + 0.02 * T).tolist()
    md.velocity.x = np.maximum(0.0, v + a_model * T).tolist()
    md.acceleration.x = np.full_like(T, a_model).tolist()
    md.orientation.z = (curv * v * T).tolist()
    md.orientationRate.z = np.full_like(T, curv * v).tolist()
    md.action.desiredAcceleration = a_model
    md.action.shouldStop = bool(v < 0.5 and a_model < 0)
    md.meta.disengagePredictions.gasPressProbs = [1.0] * 6
    md.laneLineProbs = [0.9, 0.9, 0.9, 0.9]
    mdn = messaging.new_message("liveMapDataNAP").liveMapDataNAP
    mdn.speedLimit, mdn.speedLimitValid = float(lim), True
    mdn.nextSpeedLimit = float(lim - 4.5) if (k // 300) % 3 == 1 else 0.0
    mdn.nextSpeedLimitDistance = 120.0
    mdn.approachingRoundabout = 100 < rb <= 200
    mdn.onRoundabout = 0 < rb <= 100
    mdn.roundaboutDistance = float(max(0, rb - 100))
    mdn.source = "osm"
    yield SM({"radarState": radar, "carState": cs, "controlsState": ctl, "selfdriveState": sd, "carControl": cc,
              "vehicleParameters": lpm, "modelV2": md, "liveMapDataNAP": mdn,
              "pathObstacleVisionNAP": messaging.new_message("pathObstacleVisionNAP").pathObstacleVisionNAP},
             int(k * 5e7))


class Pub:
  def send(self, service, msg):
    self.msg = msg


def plan_dict(p):
  d = p.longitudinalPlan.to_dict()
  return {k: v for k, v in d.items() if k not in SKIP}


def compare(Base, preap, exp_mode, seed, frames, map_mode):
  rng = np.random.default_rng(seed)
  prm = Params(map_mode=map_mode, accel=int(rng.choice([1, 1, 5])), follow=int(rng.integers(1, 8)))
  a = Base(carparams(preap), init_v=0.0, params=prm)
  b = LongitudinalPlanner(carparams(preap), init_v=0.0, params=prm)
  pa, pb = Pub(), Pub()
  n = 0
  for sm in drive(rng, frames, exp_mode):
    a.update(sm)
    b.update(sm)
    a.publish(sm, pa)
    b.publish(sm, pb)
    da, db = plan_dict(pa.msg), plan_dict(pb.msg)
    if da != db:
      diff = {k: (da.get(k), db.get(k)) for k in set(da) | set(db) if da.get(k) != db.get(k)}
      return n, diff
    n += 1
  return n, None


def main():
  from openpilot.common.swaglog import cloudlog
  cloudlog.setLevel(logging.CRITICAL + 1)  # the planners' 2 Hz qlog lines are not the comparison
  ap = argparse.ArgumentParser()
  ap.add_argument("--base", default="7d498afd15")
  ap.add_argument("--drives", type=int, default=40)
  ap.add_argument("--frames", type=int, default=2400)
  args = ap.parse_args()
  Base = load_base(args.base)
  total = 0
  bad = 0
  cases = []
  for i in range(args.drives):
    cases.append((True, False, 1000 + i, [0, 2, 3][i % 3]))  # Pre-AP, Experimental Mode OFF
  for i in range(max(2, args.drives // 8)):
    cases.append((False, True, 5000 + i, 0))                 # stock car, Experimental Mode ON
  for preap, exp_mode, seed, mm in cases:
    n, diff = compare(Base, preap, exp_mode, seed, args.frames, mm)
    total += n
    if diff is not None:
      bad += 1
      print(f"DIFF preap={preap} exp={exp_mode} seed={seed} frame={n}: {diff}")
  print(f"compared {total} published plans over {len(cases)} drives: {bad} drives differ")
  # Sensitivity: the same harness must SEE the change with Experimental Mode on (Pre-AP).
  seen = sum(compare(Base, True, True, 9000 + i, args.frames, 0)[1] is not None for i in range(3))
  print(f"sensitivity: Pre-AP with Experimental Mode ON differs in {seen}/3 drives (expected 3/3)")
  sys.exit(1 if bad or seen == 0 else 0)


if __name__ == "__main__":
  main()
