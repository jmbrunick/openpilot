"""NAP Lateral Control settings content (roundabout steering)."""
from openpilot.selfdrive.nap import speed_units

NAP_ROUNDABOUT_ASSIST = "EVRoundaboutAssist"   # roundabout_guide.PARAM_ROUNDABOUT_ASSIST
ROUNDABOUT_ASSIST_DESCRIPTION = (
  "Default Off. Pre-AP, experimental. Near a roundabout that is in the map "
  + "data, blends the steering toward the circle using GPS: keeps the right "
  + "entry until ~9 m out, then turns left smoothly and follows the lane "
  + "around. GPS is ~1-3 m off, so the camera still limits it at lane lines "
  + "and curbs, and it backs off when GPS looks poor. Wheel torque takes over "
  + "as usual. Needs Settings > NAP > Map Speed Limit > Refresh maps (or map "
  + "pack v4) so the ring is mapped. Off = model only."
)
NAP_ROUNDABOUT_TEMPLATE = "EVRoundaboutTemplate"   # nap_roundabout_template.PARAM_ROUNDABOUT_TEMPLATE
ROUNDABOUT_TEMPLATE_DESCRIPTION_MPH = (
  "Default On (nap-alpha testing). Pre-AP. On a mapped single-lane roundabout "
  + "(12-30 m radius) steers your own line: swing right, turn in, circle, exit. "
  + "No blinker = keep circling; right blinker = next exit at least 25 m ahead; "
  + "right blinker before entry = first exit. Chimes after 1 lap, hands back "
  + "after 1.25 laps or 20 s. Only engages under ~17 mph (20 m ring), with GPS "
  + "under 5 m and no takeover on the approach; otherwise the model steers. "
  + "Steering only, speed unchanged. Off = model only."
)
ROUNDABOUT_TEMPLATE_DESCRIPTION_KPH = (
  "Default On (nap-alpha testing). Pre-AP. On a mapped single-lane roundabout "
  + "(12-30 m radius) steers your own line: swing right, turn in, circle, exit. "
  + "No blinker = keep circling; right blinker = next exit at least 25 m ahead; "
  + "right blinker before entry = first exit. Chimes after 1 lap, hands back "
  + "after 1.25 laps or 20 s. Only engages under ~27 km/h (20 m ring), with GPS "
  + "under 5 m and no takeover on the approach; otherwise the model steers. "
  + "Steering only, speed unchanged. Off = model only."
)
ROUNDABOUT_TEMPLATE_DESCRIPTION = speed_units.units_text(ROUNDABOUT_TEMPLATE_DESCRIPTION_MPH, ROUNDABOUT_TEMPLATE_DESCRIPTION_KPH)
NAP_ROUNDABOUT_CAP20 = "EVRoundaboutCap20"   # nap_roundabout_template.PARAM_ROUNDABOUT_CAP20
ROUNDABOUT_CAP20_DESCRIPTION_MPH = (
  "Default On (nap-alpha testing). Pre-AP, with Roundabout Template Steering. "
  + "While the template steers a ring at 21 mph or less, the steering limit is "
  + "raised from 3.0 (3.6 panda) to 4.0 m/s^2 so about 20 mph works on a 20 m "
  + "ring (gate: 20.5 mph on a 20 m ring, 19.7 mph on a 17 m ring). The panda "
  + "allows it only while openpilot flags the ring and its own speed is 21 mph "
  + "or less. Needs the panda firmware from this build (flashed on boot). "
  + "Off = the stock limit and the ~17 mph gate."
)
ROUNDABOUT_CAP20_DESCRIPTION_KPH = (
  "Default On (nap-alpha testing). Pre-AP, with Roundabout Template Steering. "
  + "While the template steers a ring at 34 km/h or less, the steering limit is "
  + "raised from 3.0 (3.6 panda) to 4.0 m/s^2 so about 32 km/h works on a 20 m "
  + "ring (gate: 33 km/h on a 20 m ring, 32 km/h on a 17 m ring). The panda "
  + "allows it only while openpilot flags the ring and its own speed is 34 km/h "
  + "or less. Needs the panda firmware from this build (flashed on boot). "
  + "Off = the stock limit and the ~27 km/h gate."
)
ROUNDABOUT_CAP20_DESCRIPTION = speed_units.units_text(ROUNDABOUT_CAP20_DESCRIPTION_MPH, ROUNDABOUT_CAP20_DESCRIPTION_KPH)
