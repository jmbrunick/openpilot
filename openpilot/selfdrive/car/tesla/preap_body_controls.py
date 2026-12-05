"""Pre-AP wiper / high-beam on the forwarded stalk.

DAS_bodyControls DAS_wiperSpeed and DAS_highLowBeamDecision were ignored by
this pre-AP Model S and raised a controls mismatch. Those DAS fields stay 0
(stock teslacan blinker-only TX). This rewrites the wiper/beam byte on
the 0x45 STW_ACTN_RQ frame NAP already forwards for stalk spoof.

Justin’s parked capture (ignore counter/checksum):
  rest        00ff00....  byte after ff is 0x00
  wipers on   00ff10....  high nibble of that byte is 1
  washer      00ff20....  do not send
  high beams  00ff04....  low nibble of that byte is 4

DBC HiBmLvr_Stat is a 2-bit enum, not a latched-on state:
  0 IDLE, 1 HIBM_ON_PSD (nibble 4), 2 HIBM_FLSH_ON_PSD (nibble 8), 3 SNA.
There is no separate low-beam press. candump src 0 is the live stalk RX;
src 128 is our TX echo (returned | 0x80) — not a panda 0↔2 relay. The body
hears both on party bus 0. A pulse-then-SNA extra TX lost to repeating
bus-0 IDLE. The real stalk continuously sends 00ff04 (HIBM_ON_PSD) while
high beams are held — not a one-shot press.

While High is selected, keep sending 00ff04 (nibble 4 held) on the
live-counter in-place replacement of 0x45 so the body keeps seeing
high-beam pressed and bus-0 IDLE cannot last-win as a cancel. Off/Low
return the real stalk. Do not pulse 4 then drop to SNA or rest.

Off leaves the driver’s real stalk nibble alone (do not force 0).
Settings UI is Off or Auto only (persist 0 / 3). Legacy Int(1)/On(2)
coerce to Off at read. Camera Auto does not use TIPWIPE. Auto overlays
WprSw6Posn INTERVAL1 (collar=1) and WprWashSw_Psd=0 only when all of:
setting is Auto, the vehicle is on, gear is Drive or Reverse, vEgo is
above a small creep floor, and the 3X road camera sees a rainy or
icy/frosted windshield (unwarped ROAD Y). Park, Neutral, and standstill
(v≈0) never Auto-wipe, even with the car on. Physical collar Off=0
Int1=1 Int2=2 Low=5 High=6; Int1 already timed-wipes on this BCM.
A physical collar flick Off→Int1→Off within 1.0 s toggles NAP Auto
on/off; the stock stalk stays Off. No stalk Auto required.

Live stalk Off repeats collar=0 on bus 0. A 10 Hz Int hold loses that
last-win, so Auto wipe extra-forwards every card frame (~100 Hz) like
High: live MC, in-place 0x45, resign CRC, collar=1 held. candump src 0
is the live stalk; src 128 is our TX echo (returned | 0x80).

Pre-AP latches ~32 s intermittent from TIPWIPE nibble 1. Bus-0 rest does
not cancel that. Collar Int1 is a held position — live Off would cancel
if it last-wins, so Auto dry still extra-forwards rest with collar forced
0 (and wash 0) at the 10 Hz slot. On the falling edge of wipe, send
several rest frames immediately (do not wait for the next 10 Hz slot).
Park/Neutral/standstill stay wipe=0 and use that same cancel if we had been wiping.
Do not force wipe on dry glass. Off that never Auto-wiped still leaves
the stalk alone.

Dry overcast must not acquire or keep HOLD. Off is the escape. Default
Off — Auto is opt-in. No spray. No auto high-beam. Do not flash.
Do not inject a second 0x45 — overlay the existing forwarded frame and
recompute CRC the same way create_action_request already does.

Panda already allows TX of 0x45 on bus 0 (stalk spoof whitelist). The TX
hook does not gate 0x45 on controls_allowed — stock-CC engage already
sends this ID while disengaged. 0x3E9 DAS_bodyControls *is* gated; that
is why this must not use DAS. Do not bypass safety if that ever
changes. Do not fake this through another ID.

Auto is not gated on cruiseEnabled, latActive, or a stalk pull.
Legacy Int/On packing still maps to TIPWIPE for tests; live params
coerce those values to Off.

Known risk: pre-AP may still see the real stalk rest on bus 0. Auto
holds INTERVAL1 at high rate so Off cannot last-win, not a pulse.

SUPERSEDED for Auto (Nov 2 2026 CAN collision): the high-rate hold and
10 Hz dry rest were a second free-running 0x45 transmitter and caused
16-17x TX-error bursts and one canError / TC-regen latch. Auto now sends
at most one phase-aligned frame per real stalk frame (see
STW_PHASE_* below). The inline ESP32 stalk gateway is the proper fix.
"""

# Params / UI. 0 is off (today's forwarded stalk). Indexes, not raw DBC.
import threading
import time

NAP_WIPER_SPEED = "NAPWiperSpeed"
NAP_WIPER_SENSITIVITY = "NAPWiperSensitivity"
NAP_HIGH_LOW_BEAM = "NAPHighLowBeam"
NAP_WIPER_HUD_PENDING = "NAPWiperHudPending"

WIPER_SETTING_OFF = 0
WIPER_SETTING_INTERMITTENT = 1
WIPER_SETTING_ON = 2
WIPER_SETTING_AUTO = 3
WIPER_SENSITIVITY_DEFAULT = 2
# Physical collar Off→Int1→Off within this window toggles NAP Auto.
STALK_FLICK_WINDOW_S = 1.0
STALK_FLICK_COOLDOWN_S = 0.25
WIPER_HUD_OFF = "Wipers Off"
WIPER_HUD_AUTO = "Wipers Auto"
WIPER_HUD_DURATION_S = 2.5
# Garage / stopped-in-Drive: do not Auto-wipe below this (m/s). Unknown
# speed does not suppress so Drive tests without vEgo still wipe.
AUTO_WIPE_CREEP_MS = 0.5
BEAM_SETTING_OFF = 0
BEAM_SETTING_LOW = 1
BEAM_SETTING_HIGH = 2

STW_ACTN_RQ_ADDR = 0x45
STW_WIPER_BEAM_BYTE = 2
STW_WIPER_ON = 0x10
STW_WASHER_SPRAY = 0x20
STW_TURN_MASK = 0x03  # TurnIndLvr_Stat. Do not touch — blinker lat-pause.
STW_HIBM_MASK = 0x0C  # HiBmLvr_Stat bits 2-3 of the captured byte.
STW_HIGH_BEAM = 0x04  # HIBM_ON_PSD — held while High is selected
STW_HIGH_BEAM_FLASH = 0x08  # HIBM_FLSH_ON_PSD — never send
STW_WASH_MASK = 0x30  # WprWashSw_Psd bits 4-5. 0=NPSD 1=TIPWIPE 2=WASH.
STW_COLLAR_BYTE = 6
STW_COLLAR_MASK = 0x07  # WprSw6Posn bits 0-2. MC lives in the high nibble.
STW_COLLAR_INTERVAL1 = 1  # Physical Int1. Camera Auto wipe command.
STW_FORWARD_SLOT = 10
# Falling-edge rest: several 10 ms frames so Pre-AP drops latched Int now.
STW_CANCEL_BURST_N = 3
# Phase-aligned Auto TX (CAN collision fix, Nov 2 2026 incident). The real
# stalk sends 0x45 every 100 ms (rlog 1eb: median 100.0 ms, p5 90.9, p95
# 109.3, MC +1 every frame). Our old 10 Hz rest + ~100 Hz INTERVAL1 hold
# put a second transmitter on the same ID at random phase; when both start
# arbitration together the data differs (collar/CRC), both see a bit error
# and retry in lockstep ~16x until the panda goes error-passive, and once
# (seg 72) the stalk's frames vanished for 730 ms -> canError, car latched
# TC/regen off. Now Auto TXes at most ONE 0x45 per real stalk frame, on the
# first card frame after a new stalk MC is seen (~0-15 ms after it, ~85 ms
# before the next one), so the two transmitters never queue together.
# Never TX on a stale stalk (no new MC) — if the stalk is silent we stay silent.
STW_PHASE_MAX_AGE_FRAMES = 1  # card frames (10 ms) after the new stalk MC.
# Ours carries the stalk's NEXT counter so a counter-checking receiver takes
# ours as the newest frame (the stalk's following frame then repeats it).
STW_PHASE_MC_OFFSET = 1

_ORIG_CREATE_ACTION_REQUEST = None
_ORIG_STOCK_CC_UPDATE = None
_installed = False
_rain_needed_override = None
_live_cs = None
_vehicle_on_override = None
_gear_override = None
_v_ego_override = None
_cereal_gear_override = None
_cereal_gear_forced = False
# Last carState card published. Not a subscriber — card is already at the cap.
_published_car_state = None
# Names for Drive/Reverse. Pre-AP DI_torque2 is DI_GEAR_D / DI_GEAR_R.
_DRIVE_GEARS = (
  "drive", "reverse", "d", "r",
  "di_gear_d", "di_gear_r", "di_gear_drive", "di_gear_reverse",
)
_PARK_NEUTRAL_GEARS = (
  "park", "neutral", "p", "n",
  "di_gear_p", "di_gear_n", "di_gear_park", "di_gear_neutral",
)
# cereal/opendbc GearShifter.drive=2 reverse=4. Tesla DI_gear R=2 D=4 — both allowed.
_DRIVE_INTS = frozenset({2, 4})
# GearShifter.park=1 neutral=3. Not 0 — unknown must fall through to cereal.
_PARK_NEUTRAL_INTS = frozenset({1, 3})
_GEAR_ATTRS = (
  "gearShifter", "gear_shifter", "gear", "shifter",
  "DI_gear", "di_gear",
)
_AUTO_DEBUG_S = 1.0
# First Auto stock_cc must not connect ROAD during engage (modeld + GIL).
RAIN_HELPER_START_DELAY_S = 2.5
_last_auto_log_t = 0.0
_last_status_put_t = 0.0
_last_status_gate = None
_status_disk_once = True
_last_gear_src = "none"
_last_wiper_req = False
_wiper_cancel_burst = 0
_stw_last_mc = None
_stw_mc_age = 0
_stw_sent_mc = None
_params = None
_rain_mod = None
_rain_import_started = False
_auto_since_t = 0.0
_GEAR_SHIFTER_ENUMS = None
_wiper_migrated = False
_stalk_prev_collar = None
_stalk_flick_t0 = 0.0
_stalk_flick_valid = False
_stalk_cooldown_until = 0.0


def _tesla_can():
  from opendbc.car.tesla.preap.teslacan import TeslaCANPreAP
  return TeslaCANPreAP


def _stock_cc():
  from opendbc.car.tesla.preap.stock_cc_spoofer import StockCCSpoofer
  return StockCCSpoofer


def register_nap_body_params():
  """Expose the test keys on NAPParamKeys / DEFAULTS for settings reset."""
  from opendbc.car.tesla.preap.nap_params import DEFAULTS, NAPParamKeys
  NAPParamKeys.WIPER_SPEED = NAP_WIPER_SPEED
  NAPParamKeys.WIPER_SENSITIVITY = NAP_WIPER_SENSITIVITY
  NAPParamKeys.HIGH_LOW_BEAM = NAP_HIGH_LOW_BEAM
  DEFAULTS[NAP_WIPER_SPEED] = WIPER_SETTING_OFF
  DEFAULTS[NAP_WIPER_SENSITIVITY] = WIPER_SENSITIVITY_DEFAULT
  DEFAULTS[NAP_HIGH_LOW_BEAM] = BEAM_SETTING_OFF


def wiper_test_requested(setting: int, rain_needed: bool = False) -> bool:
  """Int and On hold TIPWIPE nibble 1. Auto wipe is true only while wet.

  Gear / vehicle-on are applied in requested_wiper_test, not here, so packing
  tests can still check the flag without a CarState. Auto TX is INTERVAL1
  (collar=1), not this nibble — see requested_auto_collar_posn.
  """
  s = int(setting)
  if s in (WIPER_SETTING_INTERMITTENT, WIPER_SETTING_ON):
    return True
  if s == WIPER_SETTING_AUTO:
    return bool(rain_needed)
  return False


def high_beam_test_requested(setting: int) -> bool:
  """Only High spoofs. Low/Off leave the stalk — forcing 0 fights a held lever."""
  return int(setting) == BEAM_SETTING_HIGH


def hibm_nibble(dat: bytes) -> int:
  if len(dat) <= STW_WIPER_BEAM_BYTE:
    return 0
  return dat[STW_WIPER_BEAM_BYTE] & STW_HIBM_MASK


def stw_collar_posn(dat: bytes) -> int:
  if len(dat) <= STW_COLLAR_BYTE:
    return 0
  return dat[STW_COLLAR_BYTE] & STW_COLLAR_MASK


def stw_wash(dat: bytes) -> int:
  """WprWashSw_Psd: 0 NPSD, 1 TIPWIPE, 2 WASH, 3 SNA."""
  if len(dat) <= STW_WIPER_BEAM_BYTE:
    return 0
  return (dat[STW_WIPER_BEAM_BYTE] & STW_WASH_MASK) >> 4


def apply_stw_collar(dat: bytes, posn: int | None) -> bytes:
  """Force WprSw6Posn and WprWashSw_Psd=0. None is identity. Never spray.

  Keeps MC (high nibble of byte 6), turn, high-beam, and rear-wash bits.
  Camera Auto wipe is INTERVAL1 — no TIPWIPE 0x10. Auto dry forces 0.
  """
  if posn is None or len(dat) <= STW_COLLAR_BYTE:
    return bytes(dat)
  out = bytearray(dat)
  out[STW_COLLAR_BYTE] = (out[STW_COLLAR_BYTE] & ~STW_COLLAR_MASK) | (int(posn) & STW_COLLAR_MASK)
  if len(out) > STW_WIPER_BEAM_BYTE:
    out[STW_WIPER_BEAM_BYTE] = out[STW_WIPER_BEAM_BYTE] & ~STW_WASH_MASK
  return bytes(out)


def apply_stw_wiper_beam_nibbles(dat: bytes, wiper_on: bool, high_beam_on: bool,
                                clear_wiper: bool = False) -> bytes:
  """Set captured stalk nibbles. Off leaves that nibble. Never writes spray.

  High holds HIBM_ON_PSD (4) for as long as the setting is High. Only HiBm
  bits are touched — turn-indicator bits stay for blinker lat-pause.
  Auto dry / wipe-release cancel sets clear_wiper so the high nibble is
  rest 0, not a leftover 1 that would keep Pre-AP intermittent.
  """
  if len(dat) <= STW_WIPER_BEAM_BYTE:
    return bytes(dat)
  out = bytearray(dat)
  b = out[STW_WIPER_BEAM_BYTE]
  if wiper_on:
    b = (b & 0x0F) | STW_WIPER_ON
  elif clear_wiper:
    b = b & 0x0F
  if high_beam_on:
    b = (b & ~STW_HIBM_MASK) | STW_HIGH_BEAM
  out[STW_WIPER_BEAM_BYTE] = b
  return bytes(out)


def stalk_test_active(wiper_on: bool | None = None, high_beam_on: bool | None = None) -> bool:
  """Settings only. Not gated on cruiseEnabled, latActive, or a stalk pull."""
  if wiper_on is None:
    wiper_on = requested_wiper_test()
  if high_beam_on is None:
    high_beam_on = requested_high_beam_test()
  return bool(wiper_on or high_beam_on)


def extra_stw_forward_needed(can_sends, frame: int, wiper_on: bool, high_beam_on: bool,
                             wiper_cancel: bool = False, cancel_now: bool = False,
                             collar_hold: bool = False) -> bool:
  """One 0x45 when holding a nibble/collar or sending rest-cancel. Never a second frame.

  Parked / not-engaged: stock-cc only TXes 0x45 on engage/cancel. Wiper
  On/Int extra-forwards on the 10 Hz slot so TIPWIPE nibble 1 stays held.
  Camera Auto wipe extra-forwards every 10 ms like High so INTERVAL1
  last-wins against repeating bus-0 Off (collar=0). Auto dry / wipe-release
  extra-forwards rest with collar forced 0 on the 10 Hz slot so Pre-AP
  drops intermittent. Falling-edge cancel_now does not wait for the slot.
  High extra-forwards every 10 ms so held nibble 4 can last-win against
  repeating bus-0 IDLE.
  """
  if not (stalk_test_active(wiper_on, high_beam_on) or wiper_cancel or collar_hold):
    return False
  if not high_beam_on and not collar_hold and not cancel_now and int(frame) % STW_FORWARD_SLOT != 0:
    return False
  return not any(msg[0] == STW_ACTN_RQ_ADDR for msg in can_sends)


def live_stw_counter(msg_stw) -> int:
  """Use the live/relayed MC. +1 builds a second competing 0x45."""
  if not msg_stw:
    return 0
  return int(msg_stw.get("MC_STW_ACTN_RQ", 0) or 0)


def overlay_stw_wiper_beam(dat: bytes, wiper_on: bool, high_beam_on: bool, crc_fn=None,
                           clear_wiper: bool = False, collar_posn: int | None = None) -> bytes:
  """Apply nibbles/collar and resign CRC only when the payload changed."""
  new_dat = apply_stw_wiper_beam_nibbles(dat, wiper_on, high_beam_on, clear_wiper=clear_wiper)
  new_dat = apply_stw_collar(new_dat, collar_posn)
  if new_dat == dat:
    return dat
  if crc_fn is None or len(new_dat) < 8:
    return new_dat
  out = bytearray(new_dat)
  out[7] = crc_fn(bytes(out[:7]))
  return bytes(out)


def replace_relayed_stw(dat: bytes, wiper_on: bool, high_beam_on: bool, crc_fn=None,
                        clear_wiper: bool = False, collar_posn: int | None = None) -> bytes:
  """Edit the live/relayed 0x45 payload. Do not invent a second frame."""
  return overlay_stw_wiper_beam(dat, wiper_on, high_beam_on, crc_fn=crc_fn,
                               clear_wiper=clear_wiper, collar_posn=collar_posn)


def overlay_collar_on_can_msg(msg, tesla_can, posn: int | None):
  """Force WprSw6Posn / wash=0 on a packed 0x45 TX and resign CRC.

  Last-mile so Auto INTERVAL1 still TXes if create_action_request is the
  stock packer. Identity when posn is None, tesla_can is missing, or dat
  is too short.
  """
  if msg is None or posn is None or tesla_can is None:
    return msg
  try:
    addr, dat, bus = msg[0], msg[1], msg[2]
  except (TypeError, IndexError, ValueError):
    return msg
  if int(addr) != STW_ACTN_RQ_ADDR:
    return msg
  crc_fn = getattr(tesla_can, "stw_crc", None)
  if crc_fn is None:
    return msg
  new_dat = overlay_stw_wiper_beam(bytes(dat), False, False, crc_fn=crc_fn, collar_posn=int(posn))
  if new_dat == bytes(dat):
    return msg
  return (addr, new_dat, bus)


def send_replaced_live_stw(spoofer, CS, tesla_can, bus):
  """TX the live stalk with nibbles patched, same MC as bus 0 RX."""
  msg_stw = getattr(CS, "msg_stw_actn_req", None)
  if msg_stw is None:
    return None
  button = int(msg_stw.get("SpdCtrlLvr_Stat", 0) or 0)
  if tesla_can is None:
    return spoofer._send(CS, tesla_can, bus, button)
  return tesla_can.create_action_request(button, bus, live_stw_counter(msg_stw), msg_stw)


def _get_params():
  """Reuse one Params handle. Constructing Params() every 10 ms lagged card."""
  global _params
  if _params is None:
    from openpilot.common.params import Params
    _params = Params()
  return _params


def _param_int(key: str, default: int = 0) -> int:
  try:
    val = _get_params().get(key, return_default=True)
    if val is None:
      return default
    if isinstance(val, (bytes, bytearray)):
      val = val.decode("utf-8", errors="ignore").strip()
    return int(val)
  except Exception:
    return default


def normalize_wiper_setting(setting) -> int:
  """Live Off or Auto. Legacy Int(1)/On(2) and unknowns are Off."""
  try:
    if int(setting) == WIPER_SETTING_AUTO:
      return WIPER_SETTING_AUTO
  except (TypeError, ValueError):
    pass
  return WIPER_SETTING_OFF


def wiper_hud_text(setting=None) -> str:
  if setting is None:
    setting = read_wiper_setting()
  return WIPER_HUD_AUTO if normalize_wiper_setting(setting) == WIPER_SETTING_AUTO else WIPER_HUD_OFF


def _write_wiper_setting(setting: int, announce: bool = False) -> int:
  setting = normalize_wiper_setting(setting)
  try:
    params = _get_params()
    params.put(NAP_WIPER_SPEED, int(setting))
    if announce:
      try:
        params.put_bool(NAP_WIPER_HUD_PENDING, True)
      except Exception:
        try:
          params.put(NAP_WIPER_HUD_PENDING, True)
        except Exception:
          pass
  except Exception:
    pass
  return setting


def read_wiper_setting() -> int:
  """NAPWiperSpeed as Off or Auto. Persist-coerces leftover Int/On once."""
  global _wiper_migrated
  raw = _param_int(NAP_WIPER_SPEED, WIPER_SETTING_OFF)
  setting = normalize_wiper_setting(raw)
  if setting != raw and not _wiper_migrated:
    _wiper_migrated = True
    _write_wiper_setting(setting, announce=False)
  return setting


def toggle_wiper_auto(announce: bool = True) -> int:
  """Off (or any non-Auto) → Auto; Auto → Off. Same write as settings."""
  current = read_wiper_setting()
  nxt = WIPER_SETTING_OFF if current == WIPER_SETTING_AUTO else WIPER_SETTING_AUTO
  return _write_wiper_setting(nxt, announce=announce)


def reset_wiper_stalk_detector() -> None:
  global _stalk_prev_collar, _stalk_flick_t0, _stalk_flick_valid, _stalk_cooldown_until
  global _wiper_migrated
  _stalk_prev_collar = None
  _stalk_flick_t0 = 0.0
  _stalk_flick_valid = False
  _stalk_cooldown_until = 0.0
  _wiper_migrated = False


def _live_physical_collar(cs) -> tuple[int | None, int]:
  """Raw bus-0 WprSw6Posn / wash from CS before Auto overlay."""
  msg = getattr(cs, "msg_stw_actn_req", None) if cs is not None else None
  if not isinstance(msg, dict):
    return None, 0
  try:
    collar = int(msg.get("WprSw6Posn") or 0)
  except (TypeError, ValueError):
    collar = None
  try:
    wash = int(msg.get("WprWashSw_Psd") or 0)
  except (TypeError, ValueError):
    wash = 0
  return collar, wash


def poll_wiper_stalk_shortcut(cs, now: float | None = None) -> int | None:
  """Physical collar 0→1→0 within 1.0 s toggles NAP Auto. Returns new setting or None.

  Detects from live CS.msg_stw_actn_req (bus-0 stalk), not the Auto INTERVAL1
  overlay. Wash, Int2+, Low, and High cancel the gesture. A held Int1 longer
  than 1.0 s does not toggle.
  """
  global _stalk_prev_collar, _stalk_flick_t0, _stalk_flick_valid, _stalk_cooldown_until
  if now is None:
    now = time.monotonic()
  collar, wash = _live_physical_collar(cs)
  if collar is None:
    return None
  prev = _stalk_prev_collar
  _stalk_prev_collar = collar

  if wash != 0 or collar not in (0, STW_COLLAR_INTERVAL1):
    _stalk_flick_valid = False
    _stalk_flick_t0 = 0.0
    return None

  if now < _stalk_cooldown_until:
    return None

  toggled = None
  if prev == 0 and collar == STW_COLLAR_INTERVAL1:
    _stalk_flick_t0 = now
    _stalk_flick_valid = True
  elif prev == STW_COLLAR_INTERVAL1 and collar == 0:
    if _stalk_flick_valid and _stalk_flick_t0 > 0.0 and (now - _stalk_flick_t0) <= STALK_FLICK_WINDOW_S:
      toggled = toggle_wiper_auto(announce=True)
      _stalk_cooldown_until = now + STALK_FLICK_COOLDOWN_S
    _stalk_flick_valid = False
    _stalk_flick_t0 = 0.0
  elif collar == STW_COLLAR_INTERVAL1 and _stalk_flick_valid and _stalk_flick_t0 > 0.0:
    if (now - _stalk_flick_t0) > STALK_FLICK_WINDOW_S:
      _stalk_flick_valid = False
  return toggled


def set_rain_wiper_needed(needed: bool | None) -> None:
  """Tests inject the rain/ice/wiper-need signal. None returns to the camera."""
  global _rain_needed_override
  _rain_needed_override = None if needed is None else bool(needed)


def update_live_car_state(cs) -> None:
  """Stock-cc update publishes gear / vehicle-on for Auto."""
  global _live_cs
  _live_cs = cs


def set_auto_gates(vehicle_on: bool | None = None, gear=None, v_ego=None) -> None:
  """Tests inject vehicle-on, gear, and vEgo. None leaves that field on live CS."""
  global _vehicle_on_override, _gear_override, _v_ego_override
  _vehicle_on_override = None if vehicle_on is None else bool(vehicle_on)
  _gear_override = gear
  _v_ego_override = v_ego


def set_cereal_gear(gear) -> None:
  """Tests inject cereal carState.gearShifter. None means cereal is empty."""
  global _cereal_gear_override, _cereal_gear_forced
  _cereal_gear_forced = True
  _cereal_gear_override = gear


def note_published_car_state(cs) -> None:
  """card.state_publish passes the carState it just sent. No socket."""
  global _published_car_state
  _published_car_state = cs


def reset_auto_gates() -> None:
  global _live_cs, _vehicle_on_override, _gear_override, _last_gear_src, _last_wiper_req
  global _cereal_gear_override, _cereal_gear_forced, _wiper_cancel_burst
  global _last_auto_log_t, _last_status_put_t, _last_status_gate, _auto_since_t
  global _v_ego_override, _status_disk_once, _published_car_state
  _live_cs = None
  _published_car_state = None
  _vehicle_on_override = None
  _gear_override = None
  _v_ego_override = None
  _cereal_gear_override = None
  _cereal_gear_forced = False
  _last_gear_src = "none"
  _last_wiper_req = False
  _wiper_cancel_burst = 0
  reset_stw_phase()
  _last_auto_log_t = 0.0
  _last_status_put_t = 0.0
  _last_status_gate = None
  _status_disk_once = True
  _auto_since_t = 0.0
  reset_wiper_stalk_detector()


def _gear_name(gear) -> str:
  """Token for Drive/Reverse. capnp _DynamicEnum has .name=None and str()=='drive'."""
  if gear is None:
    return ""
  tokens = []
  try:
    tokens.append(str(gear))
  except Exception:
    pass
  name = getattr(gear, "name", None)
  if isinstance(name, str) and name:
    tokens.append(name)
  for raw in tokens:
    token = str(raw).rsplit(".", 1)[-1].lower().strip()
    if token and token not in ("none", "null"):
      return token
  return ""


def _gear_int(gear):
  if isinstance(gear, bool):
    return None
  if isinstance(gear, int):
    return int(gear)
  for attr in ("raw",):
    try:
      v = getattr(gear, attr, None)
      if isinstance(v, int) and not isinstance(v, bool):
        return int(v)
    except Exception:
      pass
  try:
    return int(gear)
  except Exception:
    return None


def _gear_present(gear) -> bool:
  """True if a gear value was found. GearShifter.unknown is 0 — still present."""
  return gear is not None and gear != ""


def _gear_type_name(gear) -> str:
  if gear is None:
    return "none"
  try:
    return type(gear).__name__
  except Exception:
    return "?"


def _is_drive_or_reverse(gear) -> bool:
  """Drive/Reverse. Token first: cereal _DynamicEnum != structs.GearShifter.drive."""
  if not _gear_present(gear):
    return False
  if _gear_name(gear) in _DRIVE_GEARS:
    return True
  gi = _gear_int(gear)
  if gi in _DRIVE_INTS:
    return True
  for gs in _gear_shifter_enums():
    try:
      if gear == gs.drive or gear == gs.reverse:
        return True
    except Exception:
      pass
    try:
      if gi is not None and gi in (int(gs.drive), int(gs.reverse)):
        return True
    except Exception:
      pass
    for side in (gs.drive, gs.reverse):
      try:
        if _gear_name(gear) == _gear_name(side):
          return True
      except Exception:
        pass
  return False


def _is_park_or_neutral(gear) -> bool:
  """Known Park/Neutral. Unknown 0 is missing, not Park."""
  if not _gear_present(gear):
    return False
  name = _gear_name(gear)
  if name in _PARK_NEUTRAL_GEARS:
    return True
  if name in ("unknown", "invalid", "di_gear_invalid", "sna"):
    return False
  gi = _gear_int(gear)
  if gi in _PARK_NEUTRAL_INTS and name not in _DRIVE_GEARS:
    return True
  for gs in _gear_shifter_enums():
    for side_name in ("park", "neutral"):
      side = getattr(gs, side_name, None)
      if side is None:
        continue
      try:
        if gear == side:
          return True
      except Exception:
        pass
      try:
        if _gear_name(gear) == _gear_name(side):
          return True
      except Exception:
        pass
  return False


def _gear_known(gear) -> bool:
  """Drive/Reverse/Park/Neutral. unknown 0 is not known — fall through to cereal."""
  return _is_drive_or_reverse(gear) or _is_park_or_neutral(gear)


def _gear_shifter_enums():
  """Import once. Re-importing opendbc/cereal on the 10 ms path hit the GIL."""
  global _GEAR_SHIFTER_ENUMS
  if _GEAR_SHIFTER_ENUMS is not None:
    return _GEAR_SHIFTER_ENUMS
  found = []
  try:
    from opendbc.car import structs
    found.append(structs.CarState.GearShifter)
  except Exception:
    pass
  try:
    from opendbc.car.structs import car
    gs = car.CarState.GearShifter
    if gs not in found:
      found.append(gs)
  except Exception:
    pass
  _GEAR_SHIFTER_ENUMS = tuple(found)
  return _GEAR_SHIFTER_ENUMS


def _attr_gear(obj, attr: str):
  if obj is None:
    return None
  try:
    if isinstance(obj, dict):
      return obj.get(attr)
    return getattr(obj, attr, None)
  except Exception:
    return None


def _host_gears(host, src: str) -> list[tuple[object, str]]:
  found = []
  if host is None:
    return found
  for attr in _GEAR_ATTRS:
    gear = _attr_gear(host, attr)
    if _gear_present(gear):
      found.append((gear, src if attr == "gearShifter" else f"{src}.{attr}"))
  if isinstance(host, dict):
    for key in ("DI_gear", "gearShifter"):
      if key in host and _gear_present(host[key]):
        found.append((host[key], src))
  return found


def _cs_gear(cs) -> tuple[object, str]:
  """Live stock-cc CS is the inner parser. Drive is on CS.out / cereal carState.

  Prefer a candidate that already looks like Drive/Reverse so an inner
  unknown default cannot hide CS.out (cereal _DynamicEnum, str='drive').
  Unknown 0 is not a gear — caller may fall through to cereal.
  """
  if cs is None:
    return None, "none"
  candidates = []
  candidates.extend(_host_gears(cs, "cs"))
  out = _attr_gear(cs, "out")
  if out is not None:
    candidates.extend(_host_gears(out, "out"))
  for key in ("msg_di_torque2", "DI_torque2"):
    msg = _attr_gear(cs, key)
    if isinstance(msg, dict):
      g = msg.get("DI_gear")
      if _gear_present(g):
        candidates.append((g, "di_torque2"))
  for gear, src in candidates:
    if _is_drive_or_reverse(gear):
      return gear, src
  for gear, src in candidates:
    if _is_park_or_neutral(gear):
      return gear, src
  return None, "none"


def _read_cereal_gear() -> tuple[object, str]:
  """Published carState.gearShifter. Justin's probe: drive _DynamicEnum."""
  if _cereal_gear_forced:
    if _gear_present(_cereal_gear_override):
      return _cereal_gear_override, "cereal"
    return None, "none"
  cs = _published_car_state
  if cs is None:
    return None, "none"
  try:
    gear = _attr_gear(cs, "gearShifter")
    if not _gear_present(gear):
      gear = _attr_gear(cs, "gear")
    if _gear_known(gear):
      return gear, "cereal"
  except Exception:
    pass
  return None, "none"


def _resolved_gear() -> tuple[object, str]:
  """CS aliases first. Cereal carState when inner CS has no known gear."""
  if _gear_override is not None:
    return _gear_override, "override"
  gear, src = _cs_gear(_live_cs)
  if _gear_known(gear):
    return gear, src
  cg, csrc = _read_cereal_gear()
  if _gear_known(cg):
    return cg, csrc
  if _gear_present(gear):
    return gear, src
  return cg, csrc


def vehicle_is_on() -> bool:
  """Onroad CarState is only published while the vehicle is on."""
  if _vehicle_on_override is not None:
    return bool(_vehicle_on_override)
  return _live_cs is not None


def in_drive_gear() -> bool:
  """Drive or Reverse. Park, Neutral, and unknown do not Auto-wipe."""
  global _last_gear_src
  gear, src = _resolved_gear()
  _last_gear_src = src
  return _is_drive_or_reverse(gear)


def _read_v_ego(host) -> float | None:
  if host is None:
    return None
  for attr in ("vEgo", "v_ego"):
    try:
      v = getattr(host, attr, None)
    except Exception:
      v = None
    if v is None:
      continue
    try:
      return abs(float(v))
    except (TypeError, ValueError):
      continue
  return None


def live_v_ego() -> float | None:
  """Signed speed is folded to abs. None means unknown — do not suppress."""
  if _v_ego_override is not None:
    try:
      return abs(float(_v_ego_override))
    except (TypeError, ValueError):
      return None
  cs = _live_cs
  v = _read_v_ego(cs)
  if v is not None:
    return v
  return _read_v_ego(_attr_gear(cs, "out"))


def auto_wipe_moving() -> bool:
  """False when vEgo is known and below creep. Unknown speed does not suppress."""
  v = live_v_ego()
  if v is None:
    return True
  return v >= AUTO_WIPE_CREEP_MS


def rain_wiper_needed() -> bool:
  """Rainy or icy/frosted windshield latch. Default clear so Auto does not wipe every drive.

  Order: test override, then the 3X ROAD camera near-glass check.
  """
  if _rain_needed_override is not None:
    return bool(_rain_needed_override)
  try:
    rain = _rain_module()
    if rain is None:
      return False
    return bool(rain.windshield_rain_needed())
  except Exception:
    return False


def _rain_module():
  """Already-imported rain module only. Never import numpy on the card RT thread."""
  global _rain_mod
  if _rain_mod is not None:
    return _rain_mod
  import sys
  m = sys.modules.get("openpilot.selfdrive.car.tesla.preap_windshield_rain")
  if m is not None:
    _rain_mod = m
  return _rain_mod


def _preimport_rain_module() -> None:
  """Background numpy import. stock_cc.update must not pay this on CTRL_HIGH."""
  global _rain_mod
  try:
    from openpilot.selfdrive.car.tesla import preap_windshield_rain as rain
    _rain_mod = rain
  except Exception:
    pass


def _kick_rain_import() -> None:
  global _rain_import_started
  if _rain_import_started:
    return
  _rain_import_started = True
  threading.Thread(target=_preimport_rain_module, name="nap-wiper-import", daemon=True).start()


def _sync_rain_helper() -> None:
  """VisionIpc + numpy only while Wipers = Auto. Off must not recv ROAD."""
  global _auto_since_t
  if _rain_needed_override is not None:
    return
  setting = read_wiper_setting()
  rain = _rain_module()
  if int(setting) != WIPER_SETTING_AUTO:
    _auto_since_t = 0.0
    if rain is not None:
      try:
        rain.stop_windshield_rain_helper()
      except Exception:
        pass
    return
  now = time.monotonic()
  if _auto_since_t <= 0.0:
    _auto_since_t = now
  if rain is None:
    _kick_rain_import()
    return
  if now - _auto_since_t < float(RAIN_HELPER_START_DELAY_S):
    return
  try:
    rain.ensure_windshield_rain_helper()
  except Exception:
    pass


def _auto_status_line(setting: int, on: bool, drive: bool, rain: bool, wipe: bool,
                     moving: bool = True) -> str:
  gear, src = _resolved_gear()
  rain_bits = "rain=0"
  sens = _param_int(NAP_WIPER_SENSITIVITY, WIPER_SENSITIVITY_DEFAULT)
  acq = 0
  rpt = 0
  gap_left = 0.0
  gap_s = 0.0
  try:
    from openpilot.selfdrive.car.tesla import preap_windshield_rain as rainmod
    d = rainmod._detector
    acq_on = rainmod.acquire_threshold(sens)
    rpt_on = rainmod.repeat_threshold(sens)
    gap_s = rainmod.min_rewipe_gap_light_s(sens)
    if d is not None:
      now = time.monotonic()
      age_ms = (now - d._last_frame_t) * 1000.0 if d._last_frame_t else -1.0
      pulse_s = float(getattr(rainmod, "WIPE_PULSE_S", 0.0))
      wait_s = float(getattr(rainmod, "CLEAR_WAIT_S", 0.0))
      wipe_t0 = float(getattr(d, "_wipe_t0", 0.0) or 0.0)
      wait_t0 = float(getattr(d, "_wait_t0", 0.0) or 0.0)
      last_wipe = float(getattr(d, "_last_wipe_t0", 0.0) or 0.0)
      pulse_left = max(0.0, pulse_s - (now - wipe_t0)) if d.hold and wipe_t0 else 0.0
      wait_left = max(0.0, wait_s - (now - wait_t0)) if wait_t0 else 0.0
      acq = int(d.last_score >= acq_on)
      rpt = int(d.last_score >= rpt_on)
      if last_wipe > 0.0:
        gap_left = max(0.0, gap_s - (now - last_wipe))
      hold_need = int(getattr(d, '_acquire_n', 0) or rainmod.acquire_hold_n(sens))
      thin_s = 0.0
      try:
        thin_s = float(rainmod.thin_gap_s(sens))
      except Exception:
        thin_s = float(getattr(d, '_thin_gap_s', 0.0) or 0.0)
      thin_t0 = float(getattr(d, '_thin_t0', 0.0) or 0.0)
      thin_left = 0.0
      if thin_s > 0.0:
        if last_wipe > 0.0:
          thin_left = max(0.0, thin_s - (now - last_wipe))
        elif thin_t0 > 0.0:
          thin_left = max(0.0, thin_s - (now - thin_t0))
        else:
          thin_left = thin_s
      thin = int(getattr(d, '_thin', False) or getattr(d, '_thin_wipe', False))
      rain_bits = (
        f"hold={int(d.hold)} holdn={int(getattr(d, '_hold_n', 0))}/{hold_need} "
        + f"warm={int(getattr(d, '_warm_n', 0))}/{int(getattr(rainmod, 'WARMUP_N', 0))} "
        + f"ema={d.ema:.2f} score={d.last_score:.2f} bokeh={d.last_bokeh:.2f} blob={d.last_blob:.2f} "
        + f"speckle={d.last_speckle:.3f} sparse={d.last_sparse:.1f} struct={d.last_structure:.3f} sat={d.last_sat:.3f} "
        + f"clear={int(getattr(d, '_clear_n', 0))}/{int(getattr(rainmod, 'CLEAR_RELEASE_N', 0))} "
        + f"sens={int(sens)} acq={acq} rpt={rpt} "
        + f"heavy={int(d.last_score >= float(getattr(rainmod, 'HEAVY_ON', 2.2)))} "
        + f"pulse={pulse_left:.1f}/{pulse_s:.1f} wait={wait_left:.1f}/{wait_s:.1f} "
        + f"gap={gap_left:.1f}/{gap_s:.1f} "
        + f"thin={thin} thin_gap={thin_left:.1f}/{thin_s:.1f} "
        + f"connected={int(d.connected)} failed={int(d._failed)} frames={d.n_frames} stream={d.stream} "
        + f"helper={int(d.helper_alive)} period_s={float(getattr(rainmod, 'SCORE_PERIOD_S', 0)):.1f} "
        + f"hz={float(getattr(rainmod, 'SCORE_HZ', 0)):.1f} age_ms={age_ms:.0f} err={d.last_err or '-'}"
      )
  except Exception:
    rain_bits = "rain=err"
  gi = _gear_int(gear)
  raw = "-" if gi is None else str(gi)
  park = int(_is_park_or_neutral(gear))
  v = live_v_ego()
  v0 = int(v is not None and v < AUTO_WIPE_CREEP_MS)
  v_bits = "-" if v is None else f"{v:.2f}"
  if int(setting) == WIPER_SETTING_AUTO:
    collar_n = STW_COLLAR_INTERVAL1 if wipe else 0
    collar_bits = f"collar={collar_n} wash=0"
  else:
    collar_bits = "collar=-"
  return (
    f"nap wiper auto setting={int(setting)} on={int(on)} gear={_gear_name(gear) or '-'} gear_src={src} "
    + f"gear_type={_gear_type_name(gear)} raw={raw} drive={int(drive)} moving={int(moving)} "
    + f"rain={int(rain)} wipe={int(wipe)} "
    + f"sens={int(sens)} acq={int(acq)} rpt={int(rpt)} park={park} v0={v0} v={v_bits} "
    + f"cancel={int(wiper_rest_tx_needed(wipe))} {collar_bits} "
    + f"installed={int(_installed)} {rain_bits}"
  )


def _put_wiper_status(line: str) -> None:
  """Write NAPWiperRainStatus. Callers must rate-limit — this is the expensive put.

  First write is block=True so the key lands on disk (e0/e1 qlog InitData
  missed it when only the async put ran after loggerd snapshot, or when
  CLEAR_ON_MANAGER_START wiped the install stub). Do not clear the once
  flag before a successful put. If the key is empty later, block again.
  Later 1 Hz writes stay non-blocking on the card RT path.
  """
  global _status_disk_once
  try:
    params = _get_params()
    block = bool(_status_disk_once)
    if not block:
      try:
        cur = params.get("NAPWiperRainStatus")
        if cur is None or cur == b"" or cur == "":
          block = True
      except Exception:
        block = True
    try:
      params.put("NAPWiperRainStatus", line, block=block)
      _status_disk_once = False
    except TypeError:
      params.put("NAPWiperRainStatus", line)
      _status_disk_once = False
  except Exception:
    pass


def _log_auto_status(setting: int, on: bool, drive: bool, rain: bool, wipe: bool,
                    moving: bool = True) -> None:
  """Params.put / cloudlog at 1 Hz, or immediately on Auto gate changes. Not every 10 ms."""
  global _last_auto_log_t, _last_status_put_t, _last_status_gate
  sens = _param_int(NAP_WIPER_SENSITIVITY, WIPER_SENSITIVITY_DEFAULT)
  gate = (int(setting), bool(on), bool(drive), bool(moving), bool(rain), bool(wipe), int(sens))
  now = time.monotonic()
  if gate == _last_status_gate and now - _last_status_put_t < _AUTO_DEBUG_S:
    return
  _last_status_gate = gate
  _last_status_put_t = now
  line = _auto_status_line(setting, on, drive, rain, wipe, moving=moving)
  if now - _last_auto_log_t >= _AUTO_DEBUG_S:
    _last_auto_log_t = now
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.info("%s", line)
    except Exception:
      pass
  _put_wiper_status(line)


def wiper_rest_tx_needed(wiper_on: bool | None = None) -> bool:
  """Only a wipe 1→0 release sends rest (a few phase-aligned frames).

  Auto dry no longer streams 10 Hz rest frames: that was a continuous
  second 0x45 transmitter (CAN collision). The live stalk already sends
  collar=0 while dry.
  """
  if wiper_on is None:
    wiper_on = _last_wiper_req
  if wiper_on:
    return False
  return _wiper_cancel_burst > 0


def reset_stw_phase() -> None:
  global _stw_last_mc, _stw_mc_age, _stw_sent_mc
  _stw_last_mc = None
  _stw_mc_age = 0
  _stw_sent_mc = None


def note_stw_rx(msg_stw) -> None:
  """Track the live stalk MC once per card frame (age in 10 ms frames)."""
  global _stw_last_mc, _stw_mc_age
  if not msg_stw:
    return
  mc = live_stw_counter(msg_stw)
  if mc != _stw_last_mc:
    _stw_last_mc = mc
    _stw_mc_age = 0
  else:
    _stw_mc_age += 1


def stw_phase_slot_open() -> bool:
  """True once per real stalk frame, right after it. Never on a stale stalk."""
  return (_stw_last_mc is not None and _stw_mc_age <= STW_PHASE_MAX_AGE_FRAMES
          and _stw_sent_mc != _stw_last_mc)


def _mark_stw_phase_sent() -> None:
  global _stw_sent_mc
  _stw_sent_mc = _stw_last_mc


def phase_stw_counter(msg_stw) -> int:
  return (live_stw_counter(msg_stw) + STW_PHASE_MC_OFFSET) & 0x0F


def _arm_wiper_cancel(prev_wiper: bool, wiper_on: bool) -> None:
  global _last_wiper_req, _wiper_cancel_burst
  if prev_wiper and not wiper_on:
    _wiper_cancel_burst = STW_CANCEL_BURST_N
  _last_wiper_req = bool(wiper_on)


def _note_wiper_cancel_frame() -> None:
  global _wiper_cancel_burst
  if _wiper_cancel_burst > 0:
    _wiper_cancel_burst -= 1


def requested_auto_collar_posn(wiper_on: bool | None = None) -> int | None:
  """INTERVAL1 while Auto wants wipe; 0 while Auto rest-cancel; else live collar.

  Live settings are Off or Auto. Camera Auto is collar=1.
  """
  if int(read_wiper_setting()) != WIPER_SETTING_AUTO:
    return None
  if wiper_on is None:
    wiper_on = requested_wiper_test()
  return STW_COLLAR_INTERVAL1 if wiper_on else 0


def requested_wiper_test() -> bool:
  global _last_wiper_req
  setting = read_wiper_setting()
  _sync_rain_helper()
  if int(setting) == WIPER_SETTING_AUTO:
    on = vehicle_is_on()
    drive = in_drive_gear()
    moving = auto_wipe_moving()
    rain = False
    try:
      rain = rain_wiper_needed()
    except Exception:
      rain = False
    wipe = bool(on and drive and moving and rain)
    _last_wiper_req = wipe
    _log_auto_status(setting, on, drive, rain, wipe, moving=moving)
    return wipe
  wipe = wiper_test_requested(setting)
  _last_wiper_req = wipe
  return wipe


def requested_high_beam_test() -> bool:
  return high_beam_test_requested(_param_int(NAP_HIGH_LOW_BEAM, BEAM_SETTING_OFF))


def create_action_request_with_overlay(self, button_to_press, bus, counter, msg_stw=None):
  """Forward the live stalk, then overlay the test nibbles on that same frame."""
  orig = _ORIG_CREATE_ACTION_REQUEST
  if orig is None:
    orig = _tesla_can().create_action_request
  addr, dat, out_bus = orig(self, button_to_press, bus, counter, msg_stw)
  wiper = requested_wiper_test()
  auto_collar = requested_auto_collar_posn(wiper)
  tipwipe = bool(wiper and auto_collar is None)
  clear = bool(wiper_rest_tx_needed(wiper) or auto_collar == 0)
  dat = replace_relayed_stw(dat, tipwipe, requested_high_beam_test(),
                            crc_fn=self.stw_crc, clear_wiper=clear and not tipwipe,
                            collar_posn=auto_collar)
  return addr, dat, out_bus


def stock_cc_update_with_overlay(self, CS, frame, tesla_can, can_bus_party):
  """Keep the single 0x45 TX path. When the test is on, forward if idle this slot.

  Does not read cruiseEnabled, latActive, or CC.enabled. High extra-forwards
  every 10 ms with held nibble 4 on the live-counter frame; Int/On keep
  forwarding TIPWIPE on the 10 Hz slot. Camera Auto wipe extra-forwards
  every 10 ms like High with WprSw6Posn=INTERVAL1 and WprWashSw_Psd=0 so
  live stalk Off (collar=0) cannot last-win. Auto dry / wipe-release
  extra-forwards rest (collar 0, wash 0, TIPWIPE cleared) on the 10 Hz
  slot so Pre-AP drops intermittent; a wipe 1→0 burst does not wait for
  the slot.   Auto reads gear and vEgo from this CS: Park/Neutral/standstill stay
  wipe=0 and still cancel if we had been wiping. Scoring/status keep
  running so Connect digs can see park/v0 suppress. Primes the ROAD
  VisionIpc helper only while Auto so poll() does not recv on this
  CTRL_HIGH thread. Off stops the helper. Physical collar 0→1→0 within
  1 s toggles NAP Auto from the live bus-0 stalk (before overlay).
  """
  orig = _ORIG_STOCK_CC_UPDATE
  if orig is None:
    orig = _stock_cc().update
  update_live_car_state(CS)
  poll_wiper_stalk_shortcut(CS)
  _sync_rain_helper()
  prev_wiper = _last_wiper_req
  wiper = requested_wiper_test()
  _arm_wiper_cancel(prev_wiper, wiper)
  auto_collar = requested_auto_collar_posn(wiper)
  collar_hold = auto_collar == STW_COLLAR_INTERVAL1
  high_setting = requested_high_beam_test()
  cancel = wiper_rest_tx_needed(wiper)
  cancel_now = bool(cancel and _wiper_cancel_burst > 0)
  msg_stw = getattr(CS, "msg_stw_actn_req", None)
  note_stw_rx(msg_stw)
  can_sends = orig(self, CS, frame, tesla_can, can_bus_party)
  had_stw = any(msg[0] == STW_ACTN_RQ_ADDR for msg in can_sends)
  wiper_tx = bool(collar_hold or cancel)
  if wiper_tx and not high_setting:
    # Auto wipe / release: at most one frame per real stalk frame, phase-
    # aligned right after it, next MC, CRC resigned. No 100 Hz hold.
    if not had_stw and msg_stw is not None and stw_phase_slot_open():
      button = int(msg_stw.get("SpdCtrlLvr_Stat", 0) or 0)
      if tesla_can is None:
        sent = self._send(CS, tesla_can, can_bus_party, button)
      else:
        sent = tesla_can.create_action_request(button, can_bus_party, phase_stw_counter(msg_stw), msg_stw)
      if sent is not None:
        sent = overlay_collar_on_can_msg(sent, tesla_can, auto_collar)
        can_sends.append(sent)
        had_stw = True
        _mark_stw_phase_sent()
  elif extra_stw_forward_needed(can_sends, frame, wiper, high_setting,
                                wiper_cancel=cancel, cancel_now=cancel_now,
                                collar_hold=collar_hold):
    # High beam path unchanged (separate feature; still a 100 Hz overlay).
    if msg_stw is not None:
      if high_setting or collar_hold:
        sent = send_replaced_live_stw(self, CS, tesla_can, can_bus_party)
      else:
        sent = self._send(CS, tesla_can, can_bus_party,
                          int(msg_stw.get("SpdCtrlLvr_Stat", 0) or 0))
      if sent is not None:
        sent = overlay_collar_on_can_msg(sent, tesla_can, auto_collar)
        can_sends.append(sent)
        had_stw = True
  if auto_collar is not None:
    can_sends = [overlay_collar_on_can_msg(msg, tesla_can, auto_collar) for msg in can_sends]
    had_stw = any(msg[0] == STW_ACTN_RQ_ADDR for msg in can_sends)
  if cancel and had_stw:
    _note_wiper_cancel_frame()
  # Qualified engage-stalk hold: keep stock CC asleep. In-session CANCEL TX
  # does not drop lateral (tesla_preap_tx.h: lever==CANCEL only when
  # !controls_allowed). Do not reset the spoofer's cancel_frame.
  hold = getattr(CS, "preap_cc_cancel_hold", False)
  if hold is True:
    from openpilot.selfdrive.controls.lib.gap_lock import gap_lock_cancel_hold_tx
    if gap_lock_cancel_hold_tx(had_stw, True, frame):
      from opendbc.car.tesla.values import CruiseButtons
      sent = self._send(CS, tesla_can, can_bus_party, int(CruiseButtons.CANCEL))
      if sent is not None:
        can_sends.append(sent)
  return can_sends


def install_body_controls_test():
  """Wire NAP Wipers & Lights settings to the forwarded 0x45 stalk byte.

  Does not patch DAS_bodyControls — those wiper/beam fields stay 0.
  DAS_turnIndicatorRequest stays on teslacan.create_body_controls_message,
  driven by CC.leftBlinker / rightBlinker while ALC is armed or in progress.
  """
  global _installed, _ORIG_CREATE_ACTION_REQUEST, _ORIG_STOCK_CC_UPDATE
  register_nap_body_params()
  if _installed:
    return
  tesla_can = _tesla_can()
  stock_cc = _stock_cc()
  _ORIG_CREATE_ACTION_REQUEST = tesla_can.create_action_request
  _ORIG_STOCK_CC_UPDATE = stock_cc.update
  tesla_can.create_action_request = create_action_request_with_overlay
  stock_cc.update = stock_cc_update_with_overlay
  _installed = True
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.info("nap body controls overlay installed (0x45 wiper/beam)")
  except Exception:
    pass
  _put_wiper_status(
    "nap wiper auto setting=- on=0 gear=- gear_src=none raw=- drive=0 rain=0 wipe=0 " +
    "sens=- acq=0 rpt=0 gap=- thin=0 thin_gap=- park=- v0=- collar=0 wash=0 installed=1 waiting"
  )
